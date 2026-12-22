import json
import os
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import ui_server


class TestDigitalTwinHTTPServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._orig_cwd = os.getcwd()
        os.chdir(ui_server.WORKSPACE_DIR)
        cls.httpd = ThreadingHTTPServer(("127.0.0.1", 0), ui_server.DigitalTwinHTTPHandler)
        cls.port = cls.httpd.server_address[1]
        cls.base_url = f"http://127.0.0.1:{cls.port}"
        cls.thread = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()
        cls.thread.join(timeout=2)
        os.chdir(cls._orig_cwd)

    def _request(self, method, path, body=None, headers=None):
        req_headers = dict(headers or {})
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            req_headers.setdefault("Content-Type", "application/json")
        req = urllib.request.Request(f"{self.base_url}{path}", data=data, headers=req_headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                raw = resp.read().decode("utf-8")
                return resp.status, dict(resp.headers), json.loads(raw) if raw.startswith(("{", "[")) else raw
        except urllib.error.HTTPError as e:
            raw = e.read().decode("utf-8", errors="replace")
            try:
                parsed = json.loads(raw)
            except Exception:
                parsed = raw
            return e.code, dict(e.headers), parsed

    def test_get_presets(self):
        status, _, data = self._request("GET", "/api/presets")
        self.assertEqual(status, 200)
        self.assertIn("palletizer_6dof", data)
        self.assertGreaterEqual(len(data), 5)

    def test_harness_run_api_and_validation(self):
        status, _, data = self._request("POST", "/api/harness/run", {"preset": "palletizer_6dof", "payload_kg": 2.5})
        self.assertEqual(status, 200)
        self.assertNotEqual(data["overall_status"], "FAIL")
        self.assertEqual(data["summary"]["checks_total"], 4)

        bad_status, _, err = self._request("POST", "/api/harness/run", {"machine_data": {"invalid": True}})
        self.assertEqual(bad_status, 400)
        self.assertIn("error", err)

    def test_harness_import_csv_api(self):
        csv_text = "timestamp_ms,j1,j2,gripper_state,step_name\n0,0,0,0,Home\n1500,-45,20,1,Grasp\n"
        status, _, data = self._request("POST", "/api/harness/import-csv", {"csv_text": csv_text})
        self.assertEqual(status, 200)
        self.assertEqual(data["row_count"], 2)
        self.assertEqual(data["control_trajectory"][1]["gripper"], 1)

        bad_status, _, _ = self._request("POST", "/api/harness/import-csv", {"csv_text": ""})
        self.assertEqual(bad_status, 400)

    def test_ide_ast_sandbox_blocks_dangerous_code(self):
        ok_status, _, ok_res = self._request("POST", "/api/ide/execute", {"script": "x = 42\ny = x * 2"})
        self.assertEqual(ok_status, 200)
        self.assertEqual(ok_res["status"], "executed")

        blk_status, _, blk_res = self._request("POST", "/api/ide/execute", {"script": "import os\nos.system('whoami')"})
        self.assertEqual(blk_status, 200)
        self.assertEqual(blk_res["status"], "blocked")

    def test_security_blocks_sensitive_files_ssrf_and_traversal(self):
        for forbidden in ("/.factory_config.json", "/.env", "/.git/HEAD"):
            code, _, _ = self._request("GET", forbidden)
            self.assertEqual(code, 403, f"Expected 403 for {forbidden}, got {code}")

        trav_code, _, _ = self._request("GET", "/api/tripo/status/..%2Fevil")
        self.assertEqual(trav_code, 400)

        ssrf_status, _, ssrf_data = self._request(
            "POST", "/api/test-ngrok", {"url": "http://169.254.169.254/latest/meta-data"}
        )
        self.assertEqual(ssrf_status, 200)
        self.assertFalse(ssrf_data.get("connected", True))

        _, headers, _ = self._request("GET", "/api/presets", headers={"Origin": "https://evil.example"})
        acao = headers.get("Access-Control-Allow-Origin", "")
        self.assertNotIn("*", acao)
        self.assertNotIn("evil.example", acao)

    def test_safe_upload_path_confines_to_uploads_dir(self):
        import tempfile
        from unittest.mock import patch

        with self.assertRaises(ValueError):
            ui_server.safe_upload_path("..")
        with self.assertRaises(ValueError):
            ui_server.safe_upload_path("")

        uploads_real = os.path.realpath(ui_server.UPLOADS_DIR)
        confined = ui_server.safe_upload_path("../../outside.glb")
        self.assertTrue(confined.startswith(uploads_real + os.sep))
        self.assertEqual(os.path.dirname(confined), uploads_real)

        boundary = "----TestBoundary123"
        bad_body = (
            f"--{boundary}\r\n"
            'Content-Disposition: form-data; name="file"; filename="malware.exe"\r\n'
            "Content-Type: application/octet-stream\r\n\r\n"
            "MZbad\r\n"
            f"--{boundary}--\r\n"
        ).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}/",
            data=bad_body,
            headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
            method="POST",
        )
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(req, timeout=5)
        self.assertEqual(ctx.exception.code, 400)
        ctx.exception.close()

        with tempfile.TemporaryDirectory() as tmp_dir, patch.object(ui_server, "UPLOADS_DIR", tmp_dir):
            good_body = (
                f"--{boundary}\r\n"
                'Content-Disposition: form-data; name="file"; filename="../../tool.glb"\r\n'
                "Content-Type: model/gltf-binary\r\n\r\n"
                "glTF\r\n"
                f"--{boundary}--\r\n"
            ).encode("utf-8")
            ok_req = urllib.request.Request(
                f"{self.base_url}/",
                data=good_body,
                headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
                method="POST",
            )
            with urllib.request.urlopen(ok_req, timeout=5) as resp:
                self.assertEqual(resp.status, 200)
                payload = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(payload["filename"], "tool.glb")
                self.assertTrue(os.path.isfile(os.path.join(tmp_dir, "tool.glb")))

    def test_frontend_dom_ids_and_hygiene(self):
        import re

        root = ui_server.WORKSPACE_DIR
        with open(os.path.join(root, "index.html"), encoding="utf-8") as f:
            html = f.read()
        with open(os.path.join(root, "app.js"), encoding="utf-8") as f:
            js = f.read()

        html_ids = set(re.findall(r'id=["\']([^"\']+)["\']', html))
        js_refs = set(re.findall(r'document\.getElementById\(["\']([^"\']+)["\']\)', js))
        missing = sorted(js_refs - html_ids)
        self.assertFalse(missing, f"JS references missing HTML element IDs: {missing}")

        for fname in ("index.html", "app.js", "ui_server.py", "styles.css"):
            with open(os.path.join(root, fname), encoding="utf-8") as f:
                text = f.read()
            self.assertNotIn("Alex Morgan", text, f"Personal placeholder left in {fname}")

    def test_orchestra_terminal_and_engineering_endpoints(self):
        status, _, orch = self._request(
            "POST",
            "/api/orchestra/run",
            {"preset": "palletizer_6dof", "mission": "Full HTTP Orchestra Check", "mode": "rehearsal"},
        )
        self.assertEqual(status, 200)
        self.assertEqual(orch["overall_status"], "HARMONIZED")
        self.assertEqual(len(orch["movements"]), 5)

        st_code, _, st_data = self._request("GET", "/api/orchestra/status")
        self.assertEqual(st_code, 200)
        self.assertIn("ros2_topics", st_data)

        ros_code, _, ros_data = self._request("GET", "/api/ros/topics")
        self.assertEqual(ros_code, 200)
        topic_names = {t["topic"] for t in ros_data["topics"]}
        self.assertIn("/orchestra/conductor_cue", topic_names)
        self.assertIn("/harness/verification_report", topic_names)

        t_code, _, t_res = self._request("POST", "/api/terminal/exec", {"command": "harness run"})
        self.assertEqual(t_code, 200)
        self.assertEqual(t_res["status"], "ok")
        self.assertEqual(t_res["harness_report"]["overall_status"], "PASS")

        shell_inj_code, _, inj_res = self._request("POST", "/api/terminal/exec", {"command": "rm -rf /"})
        self.assertEqual(shell_inj_code, 200)
        self.assertEqual(inj_res["status"], "error")

        exp_code, _, exp_res = self._request(
            "POST",
            "/api/engineering/export",
            {"preset": "palletizer_6dof", "format": "urdf"},
        )
        self.assertEqual(exp_code, 200)
        self.assertEqual(exp_res["harness_status"], "PASS")
        self.assertIn("<robot", exp_res["content"])


if __name__ == "__main__":
    unittest.main()
