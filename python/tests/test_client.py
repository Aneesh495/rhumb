import unittest
from unittest.mock import patch, MagicMock
import io
import json
import xml.etree.ElementTree as ET

from rhumb.types import Coord, RouteResult, TurnInstruction, MatchResult, MatchedPoint, Isochrone
from rhumb.client import RhumbClient, RhumbError

class TestRhumbTypes(unittest.TestCase):
    def test_coord_methods(self):
        c = Coord(lat=37.7749, lon=-122.4194)
        self.assertEqual(c.to_tuple(), (37.7749, -122.4194))
        self.assertEqual(c.to_geojson(), [-122.4194, 37.7749])

    def test_route_result_instantiation(self):
        step = TurnInstruction(step_number=1, instruction_text="Depart north", distance_m=250.0, duration_s=18.0)
        res = RouteResult(
            distance_m=1250.0,
            duration_s=90.0,
            node_path=[1, 2, 3],
            edge_path=[10, 11],
            geometry=[Coord(lat=37.77, lon=-122.42), Coord(lat=37.78, lon=-122.41)],
            instructions=[step]
        )
        self.assertEqual(res.distance_m, 1250.0)
        self.assertEqual(len(res.instructions), 1)
        self.assertEqual(res.instructions[0].step_number, 1)

class TestRhumbClient(unittest.TestCase):
    def setUp(self):
        self.client = RhumbClient(base_url="http://127.0.0.1:8080")

    @patch("urllib.request.urlopen")
    def test_read_timeout_is_reported_as_rhumb_error(self, open_url):
        response = open_url.return_value.__enter__.return_value
        response.read.side_effect = TimeoutError("read timed out")
        requests = {
            "health": self.client.health,
            "route": lambda: self.client.route((37.7, -122.4), (37.8, -122.3)),
            "match": lambda: self.client.match([(37.7, -122.4)]),
            "isochrone": lambda: self.client.isochrone((37.7, -122.4)),
            "tile": lambda: self.client.get_tile(0, 0, 0),
        }
        for operation, request in requests.items():
            with self.subTest(operation=operation):
                with self.assertRaisesRegex(RhumbError, "read timed out"):
                    request()

    @patch("urllib.request.urlopen")
    def test_health(self, mock_urlopen):
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps({"status": "healthy", "version": "0.1.0"}).encode("utf-8")
        mock_urlopen.return_value.__enter__.return_value = mock_resp

        data = self.client.health()
        self.assertEqual(data["status"], "healthy")
        self.assertEqual(data["version"], "0.1.0")

    @patch("urllib.request.urlopen")
    def test_health_rejects_a_success_response_without_health_data(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        for body in (b"<html>Unavailable</html>", b"[]", b'{"error":"not ready"}'):
            with self.subTest(body=body):
                response.read.return_value = body
                with self.assertRaisesRegex(RhumbError, "health"):
                    self.client.health()

    @patch("urllib.request.urlopen")
    def test_route(self, mock_urlopen):
        payload = {
            "distance_m": 2720.0,
            "duration_ms": 230800,
            "node_path": [0, 1, 2, 3],
            "edge_path": [10, 11, 12],
            "geometry": [{"lat": 37.7850, "lon": -122.4150}, {"lat": 37.7730, "lon": -122.3990}],
            "instructions": [
                {"text": "Depart on Market St", "distance_m": 350.0, "duration_ms": 25000}
            ]
        }
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps(payload).encode("utf-8")
        mock_urlopen.return_value.__enter__.return_value = mock_resp

        res = self.client.route((37.7850, -122.4150), (37.7730, -122.3990), algo="dijkstra")
        self.assertAlmostEqual(res.distance_m, 2720.0)
        self.assertAlmostEqual(res.duration_s, 230.8)
        self.assertEqual(len(res.node_path), 4)
        self.assertEqual(len(res.instructions), 1)
        self.assertEqual(res.instructions[0].instruction_text, "Depart on Market St")

    @patch("urllib.request.urlopen")
    def test_route_reads_the_daemon_geojson_response(self, mock_urlopen):
        payload = {
            "type": "FeatureCollection",
            "features": [{
                "type": "Feature",
                "geometry": {"type": "LineString", "coordinates": [[-122.4, 37.7, 21.0], [-122.3, 37.8]]},
                "properties": {"distance_m": "2720.0", "duration_ms": "230800", "duration_s": "230.8"},
            }],
        }
        mock_resp = mock_urlopen.return_value.__enter__.return_value
        mock_resp.read.return_value = json.dumps(payload).encode("utf-8")
        res = self.client.route((37.7, -122.4), (37.8, -122.3))
        self.assertEqual(res.distance_m, 2720.0)
        self.assertAlmostEqual(res.duration_s, 230.8)
        self.assertEqual([p.to_tuple() for p in res.geometry], [(37.7, -122.4), (37.8, -122.3)])
        self.assertEqual(res.instructions, [])

    @patch("urllib.request.urlopen")
    def test_empty_geojson_route_is_not_a_zero_distance_success(self, mock_urlopen):
        mock_resp = mock_urlopen.return_value.__enter__.return_value
        mock_resp.read.return_value = b'{"type":"FeatureCollection","features":[]}'
        with self.assertRaisesRegex(RhumbError, "Expected a single GeoJSON route"):
            self.client.route((37.7, -122.4), (37.8, -122.3))

    @patch("urllib.request.urlopen")
    def test_route_reports_invalid_response_encoding_and_json(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        for body in (b"<html>Unavailable</html>", bytes([255])):
            with self.subTest(body=body):
                response.read.return_value = body
                with self.assertRaisesRegex(RhumbError, "Invalid JSON in Rhumb route response"):
                    self.client.route((37.7, -122.4), (37.8, -122.3))

    @patch("urllib.request.urlopen")
    def test_route_rejects_incomplete_success_payloads(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        for body in (None, [], {}, {"distance_m": 0}, {"duration_ms": 0},
                     {"type": "FeatureCollection", "features": None},
                     {"type": "FeatureCollection", "features": [None]}):
            with self.subTest(body=body):
                response.read.return_value = json.dumps(body).encode()
                with self.assertRaises(RhumbError):
                    self.client.route((37.7, -122.4), (37.7, -122.4))

    @patch("urllib.request.urlopen")
    def test_route_preserves_explicit_zero_distance_and_duration(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        response.read.return_value = b'{"distance_m":0,"duration_ms":0}'
        route = self.client.route((37.7, -122.4), (37.7, -122.4))
        self.assertEqual((route.distance_m, route.duration_s), (0, 0))

    @patch("urllib.request.urlopen")
    def test_route_rejects_invalid_numeric_metrics_in_both_shapes(self, open_url):
        response = open_url.return_value.__enter__.return_value
        for key in ("distance_m", "duration_ms"):
            for value in (-1, True, "NaN", "Infinity", float("inf")):
                props = {"distance_m": 12, "duration_ms": 42, key: value}
                for data in (props, {"type": "FeatureCollection", "features": [{
                    "geometry": {"type": "LineString", "coordinates": [[0, 0], [1, 1]]},
                    "properties": props}]}):
                    with self.subTest(key=key, value=value, data=data):
                        response.read.return_value = json.dumps(data).encode()
                        with self.assertRaises(RhumbError):
                            self.client.route((0, 0), (1, 1))

    @patch("urllib.request.urlopen")
    def test_route_rejects_malformed_nested_legacy_fields(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        for extra in ({"instructions": {}}, {"instructions": [None]},
                      {"geometry": {}}, {"geometry": [{"lat": 4}]},
                      {"node_path": None}, {"edge_path": {}}):
            with self.subTest(extra=extra):
                response.read.return_value = json.dumps(
                    {"distance_m": 12, "duration_ms": 42, **extra}).encode()
                with self.assertRaisesRegex(RhumbError, "Invalid legacy route details"):
                    self.client.route((37.7, -122.4), (37.8, -122.3))

    @patch("urllib.request.urlopen")
    def test_route_does_not_treat_geojson_coordinate_object_as_empty_array(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        response.read.return_value = json.dumps({
            "type": "FeatureCollection",
            "features": [{
                "geometry": {"type": "LineString", "coordinates": {}},
                "properties": {"distance_m": 12, "duration_ms": 42},
            }],
        }).encode()
        with self.assertRaisesRegex(RhumbError, "Invalid distance, duration, or coordinates"):
            self.client.route((37.7, -122.4), (37.8, -122.3))

    @patch("urllib.request.urlopen")
    def test_match(self, mock_urlopen):
        payload = {
            "total_distance_m": 1104.8,
            "average_confidence": 0.85,
            "matched_points": [
                {
                    "original_lat": 37.7850,
                    "original_lon": -122.4150,
                    "matched_lat": 37.7850,
                    "matched_lon": -122.4150,
                    "edge_id": 4,
                    "confidence": 0.95
                }
            ],
            "matched_geometry": [
                {"lat": 37.7850, "lon": -122.4150}
            ]
        }
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps(payload).encode("utf-8")
        mock_urlopen.return_value.__enter__.return_value = mock_resp

        res = self.client.match([(37.7850, -122.4150), (37.7845, -122.4140)])
        self.assertAlmostEqual(res.total_distance_m, 1104.8)
        self.assertAlmostEqual(res.average_confidence, 0.85)
        self.assertEqual(len(res.matched_points), 1)
        self.assertEqual(res.matched_points[0].edge_id, 4)

    @patch("urllib.request.urlopen")
    def test_match_uses_gpx_and_preserves_daemon_geometry(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        response.read.return_value = json.dumps({
            "type": "FeatureCollection",
            "features": [{
                "type": "Feature",
                "geometry": {"type": "LineString",
                             "coordinates": [[-122.4, 37.7, 21.0], [-122.3, 37.8]]},
                "properties": {"distance_m": "2720.0"},
            }],
        }).encode()
        result = self.client.match([(37.7, -122.4), (37.8, -122.3)])
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(request.get_method(), "POST")
        self.assertEqual(request.get_header("Content-type"), "application/gpx+xml")
        self.assertEqual([n.attrib for n in ET.fromstring(request.data).findall(".//{*}trkpt")],
                         [{"lat": "37.7", "lon": "-122.4"}, {"lat": "37.8", "lon": "-122.3"}])
        self.assertEqual(sum(b"<trkpt" in line for line in request.data.splitlines()), 2)
        self.assertEqual(result.total_distance_m, 2720)
        self.assertEqual([p.to_tuple() for p in result.matched_geometry],
                         [(37.7, -122.4), (37.8, -122.3)])
        self.assertEqual(result.matched_points, [])
        self.assertIsNone(result.average_confidence)


    @patch("urllib.request.urlopen")
    def test_segmented_match_exposes_real_ranges_and_unmatched_samples(self, open_url):
        response = open_url.return_value.__enter__.return_value
        def feature(index, start, end, positions, distance):
            return {"type": "Feature", "geometry": {"type": "LineString", "coordinates": positions},
                    "properties": {"segment_index": str(index), "sample_start": str(start),
                                   "sample_end_exclusive": str(end), "geometry_points": str(end-start),
                                   "distance_m": str(distance), "distance_kind": "selected_network_transitions",
                                   "geometry_kind": "projected_samples"}}
        payload = {"type": "FeatureCollection", "summary": {
            "input_samples": 4, "matched_samples": 3, "unmatched_indices": [2],
            "segment_count": 2, "network_distance_m": 110.04, "average_confidence": 0.75},
            "features": [feature(0, 0, 2, [[0, 0], [0, 0.001]], 110.0),
                         feature(1, 3, 4, [[1, 1], [1, 1]], 0)]}
        response.read.return_value = json.dumps(payload).encode()
        points = [(0, 0), (0.001, 0), (5, 5), (1, 1)]
        result = self.client.match(points)
        self.assertEqual(result.input_samples, 4)
        self.assertEqual(result.matched_samples, 3)
        self.assertEqual(result.unmatched_indices, [2])
        self.assertEqual(result.distance_kind, "selected_network_transitions")
        self.assertEqual(result.total_distance_m, 110.04)
        self.assertEqual(result.average_confidence, 0.75)
        self.assertEqual(result.matched_geometry, [])
        self.assertEqual([(s.sample_start, s.sample_end_exclusive, len(s.geometry)) for s in result.segments],
                         [(0, 2, 2), (3, 4, 1)])
        import copy
        for key, value in (("input_samples", 5), ("segment_count", 1),
                           ("unmatched_indices", [1]), ("network_distance_m", -1)):
            broken = copy.deepcopy(payload)
            broken["summary"][key] = value
            response.read.return_value = json.dumps(broken).encode()
            with self.subTest(key=key), self.assertRaises(RhumbError):
                self.client.match(points)
        broken = copy.deepcopy(payload)
        broken["features"][1]["properties"]["sample_start"] = "1"
        response.read.return_value = json.dumps(broken).encode()
        with self.assertRaises(RhumbError):
            self.client.match(points)

    @patch("urllib.request.urlopen")
    def test_match_rejects_invalid_distance_and_confidence(self, open_url):
        response = open_url.return_value.__enter__.return_value
        for value in (-1, True, "NaN", "Infinity"):
            for payload in (
                {"matched_points": [], "total_distance_m": value},
                {"type":"FeatureCollection", "features":[{
                    "geometry": {"type":"LineString", "coordinates":[]},
                    "properties": {"distance_m":value}}]},
            ):
                with self.subTest(payload=payload):
                    response.read.return_value = json.dumps(payload).encode()
                    with self.assertRaises(RhumbError):
                        self.client.match([])
        point = {"original_lat":0, "original_lon":0, "matched_lat":0,
                 "matched_lon":0, "edge_id":1}
        for value in (-1, 1.01, True, "NaN", "Infinity"):
            for payload in (
                {"matched_points": [], "total_distance_m":0, "average_confidence":value},
                {"matched_points":[dict(point, confidence=value)], "total_distance_m":0},
            ):
                with self.subTest(payload=payload):
                    response.read.return_value = json.dumps(payload).encode()
                    with self.assertRaises(RhumbError):
                        self.client.match([])
        response.read.return_value = json.dumps({"matched_points":[dict(point, confidence=0)],
            "total_distance_m":0, "average_confidence":0}).encode()
        matched = self.client.match([])
        self.assertEqual(matched.average_confidence, 0)
        self.assertEqual(matched.matched_points[0].confidence, 0)

    @patch("urllib.request.urlopen")
    def test_match_requires_arrays_even_when_empty(self, open_url):
        response = open_url.return_value.__enter__.return_value
        for payload in (
            {"matched_points": {}, "total_distance_m": 0},
            {"matched_points": [], "matched_geometry": "", "total_distance_m": 0},
            {"type": "FeatureCollection", "features": [{
                "geometry": {"type": "LineString", "coordinates": {}},
                "properties": {"distance_m": 0}}]},
        ):
            with self.subTest(payload=payload):
                response.read.return_value = json.dumps(payload).encode()
                with self.assertRaises(RhumbError):
                    self.client.match([])
        response.read.return_value = b'{"matched_points":[],"matched_geometry":[],"total_distance_m":0}'
        self.assertEqual(self.client.match([]).matched_points, [])

    @patch("urllib.request.urlopen")
    def test_match_rejects_invalid_daemon_responses(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        for payload in (b"<html>unavailable</html>", b"[]", b"{}",
                        b'{"matched_points":[{}],"total_distance_m":12}'):
            with self.subTest(payload=payload):
                response.read.return_value = payload
                with self.assertRaisesRegex(RhumbError, "map.matching"):
                    self.client.match([(37.7, -122.4), (37.8, -122.3)])

    @patch("urllib.request.urlopen")
    def test_match_rejects_a_radius_the_daemon_cannot_apply(self, mock_urlopen):
        mock_urlopen.return_value.__enter__.return_value.read.return_value = b"{}"
        with self.assertRaisesRegex(RhumbError, "50 m"):
            self.client.match([(37.7, -122.4)], search_radius_m=100)
        mock_urlopen.assert_not_called()

    @patch("urllib.request.urlopen")
    def test_isochrone(self, mock_urlopen):
        payload = {
            "center": {"lat": 37.7850, "lon": -122.4150},
            "boundary": [
                {"lat": 37.7800, "lon": -122.4200},
                {"lat": 37.7900, "lon": -122.4100}
            ]
        }
        mock_resp = MagicMock()
        mock_resp.read.return_value = json.dumps(payload).encode("utf-8")
        mock_urlopen.return_value.__enter__.return_value = mock_resp

        iso = self.client.isochrone((37.7850, -122.4150), max_duration_seconds=300)
        self.assertEqual(len(iso.boundary), 2)
        self.assertEqual(iso.max_seconds, 300)

    @patch("urllib.request.urlopen")
    def test_isochrone_rejects_unavailable_or_incomplete_responses(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        for body in (b"<html>Unavailable</html>", bytes([255]), b"null", b"[]",
                     b"{}", b'{"boundary":null}', b'{"boundary":[{}]}'):
            with self.subTest(body=body):
                response.read.return_value = body
                with self.assertRaisesRegex(RhumbError, "[Ii]sochrone"):
                    self.client.isochrone((37.7, -122.4))

    @patch("urllib.request.urlopen")
    def test_isochrone_preserves_an_explicit_empty_legacy_boundary(self, mock_urlopen):
        mock_urlopen.return_value.__enter__.return_value.read.return_value = b'{"boundary":[]}'
        self.assertEqual(self.client.isochrone((37.7, -122.4)).boundary, [])

    @patch("urllib.request.urlopen")
    def test_isochrone_decodes_the_daemon_geojson_boundary(self, mock_urlopen):
        response = mock_urlopen.return_value.__enter__.return_value
        response.read.return_value = json.dumps({
            "type": "FeatureCollection",
            "features": [{
                "type": "Feature",
                "geometry": {"type": "Polygon",
                             "coordinates": [[[-122.4, 37.7, 21.0], [-122.3, 37.8], [-122.4, 37.7, 21.0]]]},
                "properties": {"time_ms": 45000},
            }],
        }).encode("utf-8")
        result = self.client.isochrone((37.7, -122.4), max_duration_seconds=45)
        self.assertEqual(result.max_seconds, 45)
        self.assertEqual([p.to_tuple() for p in result.boundary],
                         [(37.7, -122.4), (37.8, -122.3), (37.7, -122.4)])
        with self.assertRaisesRegex(RhumbError, "Invalid GeoJSON isochrone"):
            self.client.isochrone((37.7, -122.4), max_duration_seconds=50)

if __name__ == "__main__":
    unittest.main()

class CoordinateResponseContractTests(unittest.TestCase):
    @patch("urllib.request.urlopen")
    def test_geographic_coords_in_both_route_formats(self,request):
        response=request.return_value.__enter__.return_value
        client=RhumbClient()
        for lat,lon in ((91,0),(0,181),(True,1),(float("nan"),0)):
            for data in (
                {"distance_m":0,"duration_ms":0,"geometry":[{"lat":lat,"lon":lon}]},
                {"type":"FeatureCollection","features":[{"geometry":{"type":"LineString","coordinates":[[lon,lat]]},
                    "properties":{"distance_m":0,"duration_ms":0}}]}):
                response.read.return_value=json.dumps(data).encode()
                with self.subTest(lat=lat,lon=lon),self.assertRaises(RhumbError):
                    client.route((0,0),(0,0))
        response.read.return_value=b'{"distance_m":0,"duration_ms":0,"geometry":[{"lat":90,"lon":-180}]}'
        self.assertEqual(client.route((0,0),(0,0)).geometry[0].to_tuple(),(90,-180))

    @patch("urllib.request.urlopen")
    def test_negative_or_nonfinite_step_metrics_rejected(self,request):
        response=request.return_value.__enter__.return_value
        for value in (-1,float("inf"),True):
            response.read.return_value=json.dumps({"distance_m":1,"duration_ms":1,"instructions":[{"distance_m":value,"duration_ms":0}]}).encode()
            with self.assertRaises(RhumbError):
                RhumbClient().route((0,0),(0,0))

    @patch("urllib.request.urlopen")
    def test_legacy_match_and_isochrone_coordinates(self,request):
        response=request.return_value.__enter__.return_value
        response.read.return_value=b'{"matched_points":[{"original_lat":0,"original_lon":0,"matched_lat":91,"matched_lon":0,"edge_id":1}],"total_distance_m":1}'
        with self.assertRaises(RhumbError):
            RhumbClient().match([(0,0)])
        response.read.return_value=b'{"boundary":[{"lat":0,"lon":181}]}'
        with self.assertRaises(RhumbError):
            RhumbClient().isochrone((0,0))
