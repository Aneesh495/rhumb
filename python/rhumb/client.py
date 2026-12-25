import json
import math
import urllib.request
import urllib.parse
import urllib.error
import xml.etree.ElementTree as ET
from typing import List, Tuple, Optional, Dict, Any

from .types import Coord, RouteResult, TurnInstruction, MatchResult, MatchedPoint, Isochrone

class RhumbError(Exception):
    """Raised when the Rhumb routing engine returns an error or fails to connect."""
    pass

def _nonnegative_metric(value: Any) -> float:
    if isinstance(value, bool):
        raise ValueError("expected numeric metric")
    try:
        metric = float(value)
    except OverflowError as exc:
        raise ValueError("metric is not finite") from exc
    if not math.isfinite(metric) or metric < 0:
        raise ValueError("expected finite non-negative metric")
    return metric


def _confidence(value: Any) -> float:
    confidence = _nonnegative_metric(value)
    if confidence > 1:
        raise ValueError("expected confidence in [0, 1]")
    return confidence


def _coordinate(lat: Any, lon: Any) -> Coord:
    if isinstance(lat, bool) or isinstance(lon, bool):
        raise ValueError("expected numeric geographic coordinates")
    try:
        lat, lon = float(lat), float(lon)
    except OverflowError as exc:
        raise ValueError("coordinate is not finite") from exc
    if not (math.isfinite(lat) and math.isfinite(lon)
            and -90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("expected finite geographic coordinates in range")
    return Coord(lat=lat, lon=lon)


def _geojson_coord(position: list) -> Coord:
    # Coord is deliberately two-dimensional; do not mistake elevation for latitude.
    if not isinstance(position, list) or len(position) not in (2, 3):
        raise ValueError("expected a GeoJSON position with two or three coordinates")
    return _coordinate(position[1],position[0])


class RhumbClient:
    """High-performance client for interacting with the Rhumb geospatial engine daemon."""

    def __init__(self, base_url: str = "http://127.0.0.1:8080", timeout_s: float = 10.0):
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s

    def health(self) -> Dict[str, Any]:
        """Query engine health, uptime, and metadata."""
        url = f"{self.base_url}/api/v1/health"
        req = urllib.request.Request(url, headers={"User-Agent": "Rhumb-Python-Client/0.1.0"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError) as e:
            raise RhumbError(f"Failed to connect to Rhumb engine at {self.base_url}: {e}") from e
        except (UnicodeDecodeError, json.JSONDecodeError) as e:
            raise RhumbError("Invalid JSON in Rhumb health response") from e
        if not isinstance(data, dict):
            raise RhumbError("Expected a JSON object for Rhumb health")
        if "error" in data:
            raise RhumbError(f"Rhumb health error: {data['error']}")
        return data

    def route(
        self,
        from_coord: Tuple[float, float],
        to_coord: Tuple[float, float],
        algo: str = "dijkstra",
        profile: str = "car"
    ) -> RouteResult:
        """Compute shortest path route between two geographic coordinates."""
        params = urllib.parse.urlencode({
            "from": f"{from_coord[0]},{from_coord[1]}",
            "to": f"{to_coord[0]},{to_coord[1]}",
            "algo": algo,
            "profile": profile
        })
        url = f"{self.base_url}/api/v1/route?{params}"
        req = urllib.request.Request(url, headers={"User-Agent": "Rhumb-Python-Client/0.1.0"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError) as e:
            raise RhumbError(f"Route calculation request failed: {e}")
        except (UnicodeDecodeError, json.JSONDecodeError) as e:
            raise RhumbError("Invalid JSON in Rhumb route response") from e

        if not isinstance(data, dict):
            raise RhumbError("Expected a JSON object for the route")
        if "error" in data:
            raise RhumbError(f"Rhumb routing error: {data['error']}")

        if data.get("type") == "FeatureCollection":
            features = data.get("features", [])
            if not isinstance(features, list) or len(features) != 1:
                raise RhumbError("Expected a single GeoJSON route")
            feature = features[0]
            if not isinstance(feature, dict):
                raise RhumbError("Expected a GeoJSON route feature object")
            geometry = feature.get("geometry")
            if not isinstance(geometry, dict) or geometry.get("type") != "LineString":
                raise RhumbError("Expected a LineString for the GeoJSON route")
            props = feature.get("properties", {})
            try:
                positions = geometry["coordinates"]
                if not isinstance(positions, list):
                    raise TypeError("expected a coordinate array")
                return RouteResult(
                    distance_m=_nonnegative_metric(props["distance_m"]),
                    duration_s=_nonnegative_metric(props["duration_ms"]) / 1000.0,
                    geometry=[_geojson_coord(pos) for pos in positions],
                )
            except (KeyError, TypeError, ValueError) as exc:
                raise RhumbError("Invalid distance, duration, or coordinates in GeoJSON route") from exc

        try:
            distance_m = _nonnegative_metric(data["distance_m"])
            duration_s = _nonnegative_metric(data["duration_ms"]) / 1000.0
        except (KeyError, TypeError, ValueError) as exc:
            raise RhumbError("Invalid or missing distance or duration in route") from exc

        raw_steps = data.get("instructions", [])
        raw_points = data.get("geometry", [])
        nodes = data.get("node_path", [])
        edges = data.get("edge_path", [])
        try:
            if not all(isinstance(value, list) for value in (raw_steps, raw_points, nodes, edges)):
                raise TypeError("expected route details to be arrays")
            if not all(isinstance(item, dict) for group in (raw_steps, raw_points) for item in group):
                raise TypeError("expected route steps and points to be objects")
            instructions = [
                TurnInstruction(
                    step_number=idx + 1,
                    instruction_text=step.get("text", ""),
                    distance_m=_nonnegative_metric(step.get("distance_m", 0.0)),
                    duration_s=_nonnegative_metric(step.get("duration_ms", 0.0)) / 1000.0,
                )
                for idx, step in enumerate(raw_steps)
            ]
            geom = [_coordinate(pt["lat"],pt["lon"]) for pt in raw_points]
        except (KeyError, TypeError, ValueError) as exc:
            raise RhumbError("Invalid legacy route details") from exc

        return RouteResult(
            distance_m=distance_m,
            duration_s=duration_s,
            node_path=nodes,
            edge_path=edges,
            geometry=geom,
            instructions=instructions,
        )

    def match(
        self,
        points: List[Tuple[float, float]],
        search_radius_m: float = 50.0
    ) -> MatchResult:
        """Map-match raw GPS trajectory coordinates onto the road network using HMM Viterbi decoding."""
        if search_radius_m != 50.0:
            raise RhumbError("The daemon uses a fixed 50 m map-matching search radius")
        root = ET.Element("gpx", version="1.1", creator="rhumb-python",
                          xmlns="http://www.topografix.com/GPX/1/1")
        segment = ET.SubElement(ET.SubElement(root, "trk"), "trkseg")
        for lat, lon in points:
            # The daemon's GPX reader expects one track point per line.
            ET.SubElement(segment, "trkpt", lat=str(lat), lon=str(lon))
        ET.indent(root)
        body = ET.tostring(root, encoding="utf-8", xml_declaration=True)
        url = f"{self.base_url}/api/v1/match"
        req = urllib.request.Request(
            url,
            data=body,
            headers={
                "Content-Type": "application/gpx+xml",
                "User-Agent": "Rhumb-Python-Client/0.1.0"
            }
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError) as e:
            raise RhumbError(f"Map matching request failed: {e}") from e
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise RhumbError("Invalid JSON in Rhumb map matching result") from exc

        if not isinstance(data, dict):
            raise RhumbError("Expected a JSON object for Rhumb map matching")

        if "error" in data:
            raise RhumbError(f"Rhumb map matching error: {data['error']}")

        if data.get("type") == "FeatureCollection":
            try:
                (feature,) = data["features"]
                geometry = feature["geometry"]
                if geometry["type"] != "LineString":
                    raise ValueError("expected LineString")
                positions = geometry["coordinates"]
                if not isinstance(positions, list):
                    raise TypeError("expected a coordinate array")
                return MatchResult(
                    matched_points=[],
                    total_distance_m=_nonnegative_metric(feature["properties"]["distance_m"]),
                    average_confidence=None,
                    matched_geometry=[_geojson_coord(pos) for pos in positions],
                )
            except (KeyError, TypeError, ValueError) as exc:
                raise RhumbError("Invalid GeoJSON map-matching result") from exc

        try:
            raw_points = data["matched_points"]
            raw_geometry = data.get("matched_geometry", [])
            if not isinstance(raw_points, list) or not isinstance(raw_geometry, list):
                raise TypeError("expected matched point and geometry arrays")
            matched_pts = []
            for mp in raw_points:
                original = _coordinate(mp["original_lat"], mp["original_lon"])
                matched = _coordinate(mp["matched_lat"], mp["matched_lon"])
                matched_pts.append(MatchedPoint(
                    original_lat=original.lat,
                    original_lon=original.lon,
                    matched_lat=matched.lat,
                    matched_lon=matched.lon,
                    edge_id=int(mp["edge_id"]),
                    confidence=_confidence(mp.get("confidence", 1.0))
                ))

            geom = []
            for g in raw_geometry:
                geom.append(_coordinate(g["lat"],g["lon"]))

            return MatchResult(
                matched_points=matched_pts,
                total_distance_m=_nonnegative_metric(data["total_distance_m"]),
                average_confidence=_confidence(data.get("average_confidence", 1.0)),
                matched_geometry=geom
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise RhumbError("Invalid legacy map matching result") from exc

    def isochrone(
        self,
        center: Tuple[float, float],
        max_duration_seconds: int = 300,
        profile: str = "car"
    ) -> Isochrone:
        """Compute reachable isochrone boundary from a center point within time threshold."""
        params = urllib.parse.urlencode({
            "center": f"{center[0]},{center[1]}",
            "time": str(max_duration_seconds),
            "profile": profile
        })
        url = f"{self.base_url}/api/v1/isochrone?{params}"
        req = urllib.request.Request(url, headers={"User-Agent": "Rhumb-Python-Client/0.1.0"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError) as e:
            raise RhumbError(f"Isochrone request failed: {e}") from e
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise RhumbError("Invalid JSON in Rhumb isochrone response") from exc

        if not isinstance(data, dict):
            raise RhumbError("Expected a JSON object for Rhumb isochrone")

        if "error" in data:
            raise RhumbError(f"Rhumb isochrone error: {data['error']}")

        boundary = []
        if data.get("type") == "FeatureCollection":
            try:
                (feature,) = data["features"]
                geometry = feature["geometry"]
                if geometry["type"] != "Polygon":
                    raise ValueError("expected Polygon")
                if feature["properties"]["time_ms"] != max_duration_seconds * 1000:
                    raise ValueError("unexpected time bucket")
                # The SDK exposes a single boundary, not polygon holes.
                (outer_ring,) = geometry["coordinates"]
                boundary = [_geojson_coord(pos) for pos in outer_ring]
            except (KeyError, TypeError, ValueError) as exc:
                raise RhumbError("Invalid GeoJSON isochrone for the requested duration") from exc
        else:
            try:
                points = data["boundary"]
                if not isinstance(points, list):
                    raise TypeError("expected a boundary list")
                boundary = [_coordinate(pt["lat"],pt["lon"]) for pt in points]
            except (KeyError, TypeError, ValueError) as exc:
                raise RhumbError("Invalid legacy isochrone boundary") from exc

        return Isochrone(
            center=Coord(lat=center[0], lon=center[1]),
            max_seconds=max_duration_seconds,
            boundary=boundary
        )

    def get_tile(self, z: int, x: int, y: int) -> bytes:
        """Retrieve binary Mapbox Vector Tile (.mvt) protobuf for tile coordinates (z, x, y)."""
        url = f"{self.base_url}/tiles/{z}/{x}/{y}.mvt"
        req = urllib.request.Request(url, headers={"User-Agent": "Rhumb-Python-Client/0.1.0"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return resp.read()
        except (urllib.error.URLError, TimeoutError) as e:
            raise RhumbError(f"Vector tile request failed: {e}")
