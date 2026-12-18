"""깃허브 자동 기록: 가짜 깃허브 서버로 올리기·건너뛰기·대기 목록을 확인한다 (인터넷 안 씀)."""

import base64
import hashlib
import json
import os
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest import mock
from urllib.parse import unquote, urlparse

from laptop import github_upload as gu


class FakeGitHub:
    """git 데이터 API 중 올리기에 쓰는 것만 흉내 낸다."""

    def __init__(self):
        self.blobs, self.trees, self.commits = {}, {}, {}
        root = self._put_tree({})
        self.refs = {"main": self._put_commit("처음", root, [])}
        self.lock = threading.Lock()

    def _sha(self, kind, data):
        return hashlib.sha1(kind.encode() + data).hexdigest()

    def _put_tree(self, files):
        sha = self._sha("tree", json.dumps(files, sort_keys=True).encode())
        self.trees[sha] = dict(files)
        return sha

    def _put_commit(self, msg, tree, parents):
        sha = self._sha("commit", json.dumps([msg, tree, parents, len(self.commits)]).encode())
        self.commits[sha] = {"message": msg, "tree": tree, "parents": parents}
        return sha

    def files(self, branch):
        return self.trees[self.commits[self.refs[branch]]["tree"]]

    def handle(self, method, path, body):
        p = unquote(urlparse(path).path)
        q = urlparse(path).query
        base = f"/repos/{gu.REPO}"
        if method == "GET" and p == base:
            return 200, {"default_branch": "main", "permissions": {"push": True}}
        if p.startswith(base + "/git/ref/heads/"):
            name = p.rsplit("/", 1)[1]
            if name not in self.refs:
                return 404, {"message": "Not Found"}
            return 200, {"object": {"sha": self.refs[name]}}
        if method == "POST" and p == base + "/git/refs":
            self.refs[body["ref"].split("/")[-1]] = body["sha"]
            return 201, {"object": {"sha": body["sha"]}}
        if method == "PATCH" and p.startswith(base + "/git/refs/heads/"):
            name = p.rsplit("/", 1)[1]
            if self.refs[name] not in self.commits[body["sha"]]["parents"]:
                return 422, {"message": "Update is not a fast forward"}
            self.refs[name] = body["sha"]
            return 200, {"object": {"sha": body["sha"]}}
        if method == "GET" and p.startswith(base + "/git/commits/"):
            c = self.commits[p.rsplit("/", 1)[1]]
            return 200, {"tree": {"sha": c["tree"]}}
        if method == "POST" and p == base + "/git/blobs":
            raw = body["content"]
            data = base64.b64decode(raw) if body.get("encoding") == "base64" else raw.encode()
            sha = gu.blob_sha(data)
            self.blobs[sha] = data
            return 201, {"sha": sha}
        if method == "POST" and p == base + "/git/trees":
            files = dict(self.trees[body["base_tree"]])
            files.update({e["path"]: e["sha"] for e in body["tree"]})
            return 201, {"sha": self._put_tree(files)}
        if method == "POST" and p == base + "/git/commits":
            return 201, {"sha": self._put_commit(body["message"], body["tree"], body["parents"])}
        if method == "GET" and p.startswith(base + "/contents/"):
            branch = q.split("ref=")[1]
            sha = self.files(branch).get(p[len(base + "/contents/"):])
            if sha is None:
                return 404, {"message": "Not Found"}
            return 200, {"sha": sha, "content": base64.b64encode(self.blobs[sha]).decode()}
        return 500, {"message": f"모르는 요청 {method} {p}"}


def serve(fake):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _do(self):
            n = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(n)) if n else None
            if self.headers.get("Authorization") != "Bearer good":
                code, out = 401, {"message": "Bad credentials"}
            else:
                with fake.lock:
                    code, out = fake.handle(self.command, self.path, body)
            raw = json.dumps(out).encode()
            self.send_response(code)
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
        do_GET = do_POST = do_PATCH = _do

    srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


class UploadTest(unittest.TestCase):
    def setUp(self):
        self.fake = FakeGitHub()
        self.srv = serve(self.fake)
        self.tmp = tempfile.TemporaryDirectory()
        root = self.tmp.name
        os.makedirs(os.path.join(root, "data", "phone"))
        self.walk = os.path.join(root, "data", "walk20.csv")
        with open(self.walk, "w", encoding="utf-8") as f:
            f.write("scan,t_s,theta_deg,dist_mm,quality\n")
            for i in range(30):
                f.write(f"{i},{i * 0.15:.3f},10.0,1000.0,15\n{i},{i * 0.15:.3f},20.0,1000.0,15\n")
        with open(os.path.join(root, "data", "walk20.imu.json"), "w", encoding="utf-8") as f:
            json.dump({"phone": "phone_1.csv", "lidar_unix_s": 1.0, "matched": 5}, f)
        with open(os.path.join(root, "data", "phone", "phone_1.csv"), "w", encoding="utf-8") as f:
            f.write("phone_s,sensor,x,y,z,unit\n0,gyro,0,0,0,rad/s\n")
        self.patch = mock.patch.multiple(gu, API=f"http://127.0.0.1:{self.srv.server_port}", ROOT=root,
                                         QUEUE_PATH=os.path.join(root, "data", "github_queue.json"))
        self.patch.start()
        self.log = []

    def tearDown(self):
        self.patch.stop()
        self.srv.shutdown()
        self.srv.server_close()
        self.tmp.cleanup()

    def test_upload_with_phone_and_skip_same(self):
        self.assertIn("연결됨", gu.check("good"))
        folder = gu.upload_recording(self.walk, "good", self.log.append)
        files = self.fake.files(gu.BRANCH)
        for name in ("walk20.csv", "walk20.imu.json", "walk20.phone.csv"):  # 폰 기록은 라이다 이름을 따라감
            self.assertIn(f"{folder}/{name}", files)
        self.assertNotIn(f"{folder}/phone_1.csv", files)
        meta = json.loads(self.fake.blobs[files[f"{folder}/walk20.imu.json"]])
        self.assertEqual((meta["phone"], meta["phone_original"], meta["matched"]), ("walk20.phone.csv", "phone_1.csv", 5))
        self.assertIn(b"gyro", self.fake.blobs[files[f"{folder}/walk20.phone.csv"]])  # 내용은 그대로
        with open(self.walk.replace(".csv", ".imu.json"), encoding="utf-8") as f:  # 노트북 원본은 안 바뀜
            self.assertEqual(json.load(f)["phone"], "phone_1.csv")
        self.assertTrue(os.path.exists(os.path.join(os.path.dirname(self.walk), "phone", "phone_1.csv")))
        index = self.fake.blobs[files[gu.INDEX]].decode()
        self.assertIn("walk20.csv,30,4,있음", index)
        self.assertEqual(self.fake.files("main"), self.fake.trees[self.fake.commits[self.fake.refs["main"]]["tree"]])
        self.assertNotIn(f"{folder}/walk20.csv", self.fake.files("main"))  # main은 그대로
        # 같은 파일을 다시 올리면 건너뜀
        self.assertIsNone(gu.upload_recording(self.walk, "good", self.log.append))
        # 같은 이름, 다른 내용 → 시각을 붙여 따로 (덮어쓰지 않음)
        with open(self.walk, "a", encoding="utf-8") as f:
            f.write("30,4.500,10.0,1000.0,15\n")
        gu.upload_recording(self.walk, "good", self.log.append)
        names = [p for p in self.fake.files(gu.BRANCH) if p.startswith(folder + "/walk20_")]
        self.assertTrue(any(p.endswith(".csv") for p in names), names)
        self.assertEqual(self.fake.blobs[files[f"{folder}/walk20.csv"]].count(b"\n"), 61)

    def test_queue_when_offline_or_bad_token(self):
        done, left = gu.upload_with_queue(self.walk, "bad", self.log.append)
        self.assertEqual((done, left), (0, 1))
        self.assertTrue(any("토큰" in m for m in self.log))
        self.assertEqual(len(gu.pending()), 1)
        done, left = gu.upload_with_queue(None, "good", self.log.append)
        self.assertEqual((done, left), (1, 0))
        self.assertEqual(gu.pending(), [])

    def test_retry_when_branch_moved(self):
        gu.check("good")
        real = self.fake.handle
        moved = []

        def racing(method, path, body):
            if method == "PATCH" and not moved:  # 올리는 사이 다른 노트북이 먼저 올림
                moved.append(1)
                head = self.fake.refs[gu.BRANCH]
                tree = self.fake.commits[head]["tree"]
                self.fake.refs[gu.BRANCH] = self.fake._put_commit("다른 노트북", tree, [head])
            return real(method, path, body)
        self.fake.handle = racing
        folder = gu.upload_recording(self.walk, "good", self.log.append)
        self.assertIn(f"{folder}/walk20.csv", self.fake.files(gu.BRANCH))
        self.assertEqual(self.fake.commits[self.fake.refs[gu.BRANCH]]["parents"][0] in self.fake.commits, True)

    def test_result_snapshot_retry_and_same_names(self):
        base = os.path.splitext(self.walk)[0] + "_imu"
        files = gu.result_files("2D", base, compare=True)
        self.assertEqual(len(files), 4)
        for path in files:
            path.write_bytes(b"first")
        gu.queue_results("2D", files)
        self.assertEqual(gu.upload_with_queue(None, "bad", self.log.append), (0, 1))
        files[0].write_bytes(b"second")
        gu.queue_results("2D", files)
        self.assertEqual(gu.upload_with_queue(None, "good", self.log.append, results=False), (0, 0))
        self.assertEqual(len(gu.pending_results()), 2)
        self.assertEqual(gu.upload_with_queue(None, "good", self.log.append), (2, 0))
        uploaded = self.fake.files(gu.BRANCH)
        self.assertEqual(len(uploaded), 9)
        maps = [self.fake.blobs[sha] for k, sha in uploaded.items() if k.endswith("_map.csv")]
        self.assertCountEqual(maps, [b"first", b"second"])
        gu.queue_results("2D", files)
        head = self.fake.refs[gu.BRANCH]
        gu.upload_with_queue(None, "good", self.log.append)
        self.assertEqual(self.fake.refs[gu.BRANCH], head)
        self.assertEqual(files[0].read_bytes(), b"second")

    def test_parts_and_live(self):
        base = os.path.splitext(self.walk)[0]
        files = gu.result_files("3D", base + "_single", True, [2, 3])
        self.assertEqual(len(files), 11)
        for p in files:
            p.write_bytes(b"file")
        gu.queue_results("3D", files)
        live = files[0].with_name("live_010203.csv")
        live.write_bytes(b"live")
        gu.queue_results("live", [live])
        gu.upload_with_queue(None, "good", self.log.append)
        paths = self.fake.files(gu.BRANCH)
        self.assertEqual(len(paths), 13)
        self.assertEqual(len({os.path.dirname(k) for k in paths if "/3D/" in k}), 1)
        self.assertTrue(any(k.endswith("walk20_part03_3d.ply") for k in paths))
        self.assertTrue(any(k.endswith("live_010203.csv") for k in paths))
        self.assertEqual(len(gu.result_files("3D", base)), 3)
        self.assertEqual(len(gu.result_files("2D", base)), 3)

    def test_queued_while_uploading_and_phone_is_open(self):
        first = os.path.dirname(self.walk)
        phone = os.path.join(first, "phone", "phone_1.csv")
        gu.enqueue(self.walk)
        self.assertEqual(gu.upload_with_queue(None, "good", self.log.append, active_phone=phone), (0, 1))
        with open(phone, "ab") as f:
            f.write(b"last sample")
        other = os.path.join(first, "next.csv")
        with open(other, "w") as f:
            f.write("scan,t_s,theta_deg,dist_mm,quality\n")
        original = gu.upload_recording

        def during(*args):
            gu.enqueue(other)
            return original(*args)

        with mock.patch.object(gu, "upload_recording", during):
            self.assertEqual(gu.upload_with_queue(None, "good", self.log.append), (1, 1))
        self.assertEqual(gu.pending(), ["data/next.csv"])
        self.assertTrue(any(data.endswith(b"last sample") for data in self.fake.blobs.values()))
        self.assertEqual(gu.upload_with_queue(None, "good", self.log.append), (1, 0))

    def test_big_file_and_private_files(self):
        folder = os.path.dirname(self.walk)
        token_path = os.path.join(folder, "github_token.txt")
        with open(token_path, "w") as f:
            f.write("never-share")
        with open(self.walk.replace(".csv", ".imu.json"), "w") as f:
            json.dump({"phone": token_path}, f)
        self.assertEqual(gu.recording_files(self.walk), ([self.walk], False))
        with self.assertRaises(gu.UploadError):
            gu.queue_results("3D", [token_path])
        self.assertFalse(gu.pending_results())
        with mock.patch.object(gu, "MAX_BYTES", 500):
            gu.upload_recording(self.walk, "good", self.log.append)
        paths = self.fake.files(gu.BRANCH)
        data = b"".join(self.fake.blobs[paths[k]] for k in sorted(paths) if ".part" in k)
        with open(self.walk, "rb") as f:
            self.assertEqual(data, f.read())
        self.assertNotIn(b"never-share", self.fake.blobs.values())


if __name__ == "__main__":
    unittest.main()
