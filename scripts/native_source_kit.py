#!/usr/bin/env python3
"""Create a deterministic native source kit and test its relocated CLI."""
import argparse
import hashlib
import io
import json
import pathlib
import re
import subprocess
import tarfile
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
PATHS = ("src", "benches", "docs", "data", "web/index.html", "python/rhumb", "Makefile", "README.md", "v.mod", "scripts/test_native_http.py", "scripts/test_native_browser.py")


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def files():
    records = []
    for entry in git("ls-tree", "-rz", "HEAD", "--", *PATHS).split(b"\0"):
        if not entry:
            continue
        meta, rawpath = entry.split(b"\t", 1)
        mode, kind, oid = meta.decode().split()
        path = rawpath.decode()
        assert kind == "blob" and mode in {"100644", "100755"}, (path, mode, kind)
        data = git("cat-file", "blob", oid)
        assert (ROOT / path).read_bytes() == data, path
        records.append((path, int(mode[-3:], 8), data))
    assert records and len(records) == len({r[0] for r in records})
    return sorted(records)


def make_tar(records):
    sink = io.BytesIO()
    with tarfile.open(fileobj=sink, mode="w", format=tarfile.USTAR_FORMAT) as tar:
        for path, mode, data in records:
            meta = tarfile.TarInfo(path)
            meta.size = len(data)
            meta.mode = mode
            meta.uid = meta.gid = meta.mtime = 0
            meta.uname = meta.gname = ""
            tar.addfile(meta, io.BytesIO(data))
    return sink.getvalue()


def cli_checks(source, run_dir):
    binary = source / "bin/rhumb"

    def cli(*args):
        output = subprocess.run([str(binary), *args], cwd=run_dir, text=True,
                                capture_output=True, check=True, timeout=15)
        return re.sub(r"\x1b\[[0-9;]*m", "", output.stdout + output.stderr)

    assert "Rhumb Engine v0.1.0" in cli("--version")
    assert "Total Vertices (Nodes): 25" in cli("info")
    # A synthetic network with two connected one-way roads.
    fixture = {"type": "FeatureCollection", "features": [
        {"type": "Feature", "geometry": {"type": "LineString",
         "coordinates": [[1.0 + k * .001, 1.0], [1.0 + (k + 1) * .001, 1.0]]},
         "properties": {"name": f"road-{k}", "oneway": "yes", "speed_kph": "30"}}
        for k in range(2)]}
    network = run_dir / "network.geojson"
    network.write_text(json.dumps(fixture))
    assert "Total Vertices (Nodes): 3" in cli("info", str(network))
    summaries = set()
    for algorithm in ("dijkstra", "bi_dijkstra", "astar", "bi_astar"):
        args = ["route", "--graph", str(network), "--algo", algorithm]
        forward = cli(*args, "--from", "1.0,1.0", "--to", "1.0,1.002")
        assert "Route computed successfully!" in forward, (algorithm, forward)
        assert "Edges Traversed: 2" in forward, (algorithm, forward)
        summary = re.search(r"Total Distance: ([\d.]+) meters.*?Travel Duration: ([\d.]+) seconds",
                            forward, re.S)
        assert summary, forward
        summaries.add(summary.groups())
        reverse = cli(*args, "--from", "1.0,1.002", "--to", "1.0,1.0")
        assert "No route path could be found" in reverse and "Route computed successfully!" not in reverse
    assert len(summaries) == 1, summaries
    distance, duration = next(iter(summaries))
    assert 220.0 < float(distance) < 223.0 and 26.0 < float(duration) < 28.0
    # Test map matching through the actual binary, on the built-in sample grid.
    trace = run_dir / "trace.gpx"
    points = [(37.7850, -122.4140), (37.7850, -122.4130), (37.7850, -122.4120)]
    trace.write_text('<gpx><trk><trkseg>\n' + "\n".join(
        f'<trkpt lat="{lat}" lon="{lon}"></trkpt>' for lat, lon in points) +
        '\n</trkseg></trk></gpx>\n')
    dest = run_dir / "matched.geojson"
    output = cli("match", "--gpx", str(trace), "--output", str(dest))
    assert "Trajectory matched" in output and dest.is_file(), output
    geojson = json.loads(dest.read_text())
    assert geojson["type"] == "FeatureCollection"
    assert geojson["summary"]["matched_samples"] == 3
    assert geojson["summary"]["unmatched_indices"] == []
    assert geojson["summary"]["segment_count"] == 1
    assert "duration_s" not in geojson["features"][0]["properties"]
    coords = geojson["features"][0]["geometry"]["coordinates"]
    assert len(coords) == 3
    for (actual_lon, actual_lat), (lat, lon) in zip(coords, points):
        assert abs(actual_lon - lon) < 1e-7 and abs(actual_lat - lat) < 1e-7
    # Explicit section boundary, observed long interval, and an unmatched
    # sample are three distinct discontinuities. No straight line joins them.
    segmented = run_dir / "segmented.gpx"
    def fix(lat, lon, timestamp=None):
        body = f"<time>{timestamp}</time>" if timestamp is not None else ""
        return f'<trkpt lat="{lat}" lon="{lon}">{body}</trkpt>'
    segmented.write_text("<gpx><trk><trkseg>" +
        fix(*points[0], "1970-01-01T00:00:00Z") +
        fix(*points[1], "1970-01-01T00:00:10Z") +
        "</trkseg><trkseg>" +
        fix(*points[2], "1970-01-01T00:00:20Z") +
        fix(*points[1], "1970-01-01T00:02:31Z") +
        fix(0.0, 0.0) + fix(*points[0]) + "</trkseg></trk></gpx>")
    output = cli("match", "--gpx", str(segmented), "--output", str(dest))
    assert "Decoded Trace Segments: 4" in output, output
    geojson = json.loads(dest.read_text())
    assert geojson["summary"]["input_samples"] == 6
    assert geojson["summary"]["matched_samples"] == 5
    assert geojson["summary"]["unmatched_indices"] == [4]
    assert geojson["summary"]["segment_count"] == 4
    ranges = [(int(f["properties"]["sample_start"]), int(f["properties"]["sample_end_exclusive"]))
              for f in geojson["features"]]
    assert ranges == [(0, 2), (2, 3), (3, 4), (5, 6)], ranges
    for f in geojson["features"]:
        assert len(f["geometry"]["coordinates"]) == 2
        assert "duration_s" not in f["properties"]
    assert 0 < geojson["summary"]["network_distance_m"] < 200
    print("Detached native CLI: four forward routes, four unreachable reverse controls, three matched coordinates, and four explicit/temporal/unmatched trace segments.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=pathlib.Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    records = files()
    archive = make_tar(records)
    assert archive == make_tar(records)
    sha = hashlib.sha256(archive).hexdigest()
    (output / "rhumb-native-source.tar").write_bytes(archive)
    manifest = [{"path": p, "mode": oct(m), "bytes": len(d), "sha256": hashlib.sha256(d).hexdigest()}
                for p, m, d in records]
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (output / "SHA256SUMS").write_text(f"{sha}  rhumb-native-source.tar\n")
    print(f"Native source kit: {len(records)} Git blobs, {len(archive)} bytes, SHA256 {sha}", flush=True)
    with tempfile.TemporaryDirectory(prefix="rhumb-native-") as directory:
        root = pathlib.Path(directory)
        source = root / "source"
        source.mkdir()
        work = root / "outside"
        work.mkdir()
        with tarfile.open(fileobj=io.BytesIO(archive), mode="r:") as tar:
            assert [member.name for member in tar.getmembers()] == [p for p, _, _ in records]
            for member, (_, mode, data) in zip(tar.getmembers(), records):
                assert member.isfile() and member.mode == mode
                assert tar.extractfile(member).read() == data
            tar.extractall(source, filter="data")
        for path, _, data in records:
            assert (source / path).read_bytes() == data
        subprocess.run(["make", "test"], cwd=source, check=True, timeout=300)
        subprocess.run(["make", "build"], cwd=source, check=True, timeout=120)
        cli_checks(source, work)
        subprocess.run(["python3", str(source / "scripts/test_native_http.py"), str(source)], cwd=work, check=True, timeout=45)
        assert not (source / ".git").exists()


if __name__ == "__main__":
    main()
