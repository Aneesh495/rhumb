#!/usr/bin/env python3
"""Verify the native CLI starts a real localhost listener and serves its own routes."""
import json
import pathlib
import socket
import subprocess
import time
import tempfile
import urllib.error
import urllib.request
import sys

ROOT = pathlib.Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else pathlib.Path.cwd()
with socket.socket() as listener:
    listener.bind(("127.0.0.1", 0))
    port = listener.getsockname()[1]
base = f"http://127.0.0.1:{port}"
outside = tempfile.TemporaryDirectory(prefix="rhumb-http-")
p = subprocess.Popen([str(ROOT / "bin/rhumb"), "serve", "--host", "127.0.0.1", "--port", str(port)],
                     cwd=outside.name, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

def fetch(path, method="GET", data=None):
    request = urllib.request.Request(base + path, method=method, data=data)
    try:
        response = urllib.request.urlopen(request, timeout=2)
    except urllib.error.HTTPError as error:
        response = error
    with response:
        return response.status, response.headers.get_content_type(), response.read()

try:
    for attempt in range(40):
        if p.poll() is not None:
            raise AssertionError("serve exited without listening: " + p.stdout.read()[-2000:])
        try:
            status, mime, raw = fetch("/api/v1/health")
            break
        except (OSError, urllib.error.URLError):
            time.sleep(.1)
    else:
        raise AssertionError("native listener never became ready")
    assert status == 200 and mime == "application/json"
    assert json.loads(raw)["nodes"] == 25
    status, mime, raw = fetch("/api/v1/network")
    assert status == 200 and mime == "application/json"
    network = json.loads(raw)
    assert network["type"] == "FeatureCollection"
    edges = network["features"]
    assert len(edges) == 80 and len({e["properties"]["edge_id"] for e in edges}) == 80
    directed = {(e["properties"]["source"], e["properties"]["target"]): e["geometry"]["coordinates"] for e in edges}
    assert len(directed) == 80 and len({key[0] for key in directed}) == 25
    for (source,target), coords in directed.items():
        assert directed[target,source] == coords[::-1]
    assert fetch("/api/v1/network", "POST", b"")[0] == 405
    status, mime, raw = fetch("/api/v1/route?from=37.7850,-122.4150&to=37.7850,-122.4070&algo=astar")
    assert status == 200 and mime == "application/json"
    assert len(json.loads(raw)["features"][0]["geometry"]["coordinates"]) >= 2
    for algo in ("dijkstra", "astar", "bi_dijkstra", "bi_astar"):
        status, mime, raw = fetch(f"/api/v1/route?from=37.7850,-122.4150&to=37.7850,-122.4150&algo={algo}")
        assert status == 200 and mime == "application/json"
        same = json.loads(raw)["features"][0]
        assert same["geometry"]["type"] == "LineString"
        coords = same["geometry"]["coordinates"]
        assert coords == [[-122.415, 37.785], [-122.415, 37.785]], (algo, coords)
        assert same["properties"]["duration_ms"] == "0"
        assert same["properties"]["geometry_points"] == "1"
    data = b'<gpx><trk><trkseg>\n<trkpt lat="37.7850" lon="-122.4140"></trkpt>\n<trkpt lat="37.7850" lon="-122.4130"></trkpt>\n</trkseg></trk></gpx>'
    status, mime, raw = fetch("/api/v1/match", "POST", data)
    assert status == 200 and len(json.loads(raw)["features"][0]["geometry"]["coordinates"]) == 2
    segmented = "<gpx><trk><trkseg><trkpt lat=\"37.7850\" lon=\"-122.4140\"><time>1970-01-01T00:00:00Z</time></trkpt><trkpt lat=\"37.7850\" lon=\"-122.4130\"><time>1970-01-01T00:00:10Z</time></trkpt></trkseg><trkseg><trkpt lat=\"37.7850\" lon=\"-122.4120\"><time>1970-01-01T00:00:20Z</time></trkpt><trkpt lat=\"37.7850\" lon=\"-122.4130\"><time>1970-01-01T00:02:31Z</time></trkpt><trkpt lat=\"0\" lon=\"0\"/><trkpt lat=\"37.7850\" lon=\"-122.4140\"/></trkseg></trk></gpx>".encode()
    status, mime, raw = fetch("/api/v1/match", "POST", segmented)
    assert status == 200 and mime == "application/json"
    matched = json.loads(raw)
    assert matched["summary"]["input_samples"] == 6
    assert matched["summary"]["matched_samples"] == 5
    assert matched["summary"]["unmatched_indices"] == [4]
    assert matched["summary"]["segment_count"] == 4
    assert [(int(f["properties"]["sample_start"]), int(f["properties"]["sample_end_exclusive"])) for f in matched["features"]] == [(0, 2), (2, 3), (3, 4), (5, 6)]
    assert all("duration_s" not in f["properties"] and "duration_ms" not in f["properties"] for f in matched["features"])
    trace_path = pathlib.Path(outside.name) / "trace.gpx"
    output_path = pathlib.Path(outside.name) / "matched.geojson"
    trace_path.write_bytes(segmented)
    subprocess.run([str(ROOT / "bin/rhumb"), "match", "--gpx", str(trace_path), "--output", str(output_path)],
                   cwd=outside.name, check=True, capture_output=True, timeout=10)
    assert matched == json.loads(output_path.read_text()), "HTTP and CLI matching receipts differ"
    sys.path.insert(0, str(ROOT / "python"))
    from rhumb import RhumbClient
    sdk_match = RhumbClient(base).match_gpx(segmented.decode())
    assert sdk_match.unmatched_indices == [4] and sdk_match.matched_samples == 5
    assert [(s.sample_start, s.sample_end_exclusive, len(s.geometry)) for s in sdk_match.segments] == [(0, 2, 2), (2, 3, 1), (3, 4, 1), (5, 6, 1)]
    assert sdk_match.matched_geometry == [] and sdk_match.total_distance_m == matched["summary"]["network_distance_m"]
    assert sdk_match.distance_kind == "selected_network_transitions"
    for broken in [b'<gpx><trk><trkseg><trkpt lat="91" lon="0"/></trkseg></trk></gpx>',
                   b'<gpx><trk><trkseg><trkpt lat="0" lon="0"><time>invalid</time></trkpt></trkseg></trk></gpx>']:
        assert fetch("/api/v1/match", "POST", broken)[0] == 400
    # Tile (12,655,1583) includes part of the sample San Francisco grid.
    status, mime, raw = fetch("/api/v1/tiles/12/655/1583.mvt")
    assert status == 200 and mime == "application/vnd.mapbox-vector-tile" and raw[:1] == b"\x1a"
    status, mime, raw = fetch("/api/v1/tiles/12/-1/1583.mvt")
    assert status == 400 and "error" in json.loads(raw)
    status, mime, raw = fetch("/api/v1/route?from=invalid,invalid&to=37.7850,-122.4070")
    assert status == 400 and "error" in json.loads(raw)
    for invalid in [
        "/api/v1/route?from=37.7850,-122.4150&to=37.7850,-122.4070&algo=unknown",
        "/api/v1/route?from=37.7850,-122.4150&from=37.7850,-122.4150&to=37.7850,-122.4070",
        "/api/v1/isochrone?center=37.7850,-122.4150&time=999999999",
        "/api/v1/tiles/23/0/0.mvt",
        "/api/v1/tiles/12/4096/1583.mvt",
    ]:
        status, mime, raw = fetch(invalid)
        assert status == 400 and mime == "application/json" and "error" in json.loads(raw), invalid
    status, mime, raw = fetch("/api/v1/route?from=37.7850%2C-122.4150&to=37.7850%2C-122.4070")
    assert status == 200 and json.loads(raw)["features"]
    status, mime, raw = fetch("/api/v1/isochrone?center=37.7850,-122.4150&time=300")
    assert status == 200 and json.loads(raw)["features"]
    assert fetch("/api/v1/health", "POST", b"")[0] == 405
    assert fetch("/api/v1/match")[0] == 405
    assert fetch("/unrecognized")[0] == 404
    status, mime, raw = fetch("/")
    assert status == 200 and mime == "text/html" and b"Rhumb" in raw
    print("Native loopback listener: health, 80 exact directed network edges, route, GPX CLI/HTTP/SDK segmented parity, MVT, relocated UI, isochrone, encoded coordinates, four same-origin zero-cost routes, and eleven error/method controls.")
finally:
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    outside.cleanup()
