"use strict";

const EARTH_RADIUS_M = 6378137;

const toRad = (deg) => deg * Math.PI / 180;

// Great-circle distance in meters between two lat/lng points (haversine).
function haversineDistance(lat1, lng1, lat2, lng2) {
	const a = Math.sin(toRad(lat2 - lat1) / 2) ** 2 +
		Math.cos(toRad(lat1)) * Math.cos(toRad(lat2)) * Math.sin(toRad(lng2 - lng1) / 2) ** 2;
	return EARTH_RADIUS_M * 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
}

// Flight area polygon: xValues are longitudes, yValues are latitudes, in drawing order.
class FlightArea {
	constructor(xValues = [], yValues = []) {
		this.xValues = xValues;
		this.yValues = yValues;
	}

	// Length in meters of every side of the closed polygon.
	sideLengths() {
		const x = this.xValues, y = this.yValues, n = x.length;
		return x.map((_, i) => haversineDistance(y[i], x[i], y[(i + 1) % n], x[(i + 1) % n]));
	}

	maxLength() { return Math.max(...this.sideLengths()); }
	minLength() { return Math.min(...this.sideLengths()); }
	LowerLeft() { return [Math.min(...this.xValues), Math.min(...this.yValues)]; }
	UpperRight() { return [Math.max(...this.xValues), Math.max(...this.yValues)]; }
}

// Camera properties. Use one length unit for focal and sensor sizes.
class Camera {
	constructor(focal, pNumberX, pNumberY, sensorX, sensorY, recRate) {
		this.focal = focal;
		this.pNumberX = pNumberX;
		this.pNumberY = pNumberY;
		this.sensorX = sensorX;
		this.sensorY = sensorY;
		this.recordingRate = recRate; // seconds per picture
	}
}

// Ground length of the image's long side. Result has the unit of droneHeight.
function calcMaxDistFromFixedHeight(sensorX, droneHeight, focalLength) {
	return sensorX * droneHeight / focalLength;
}

// Ground length of the image's short side, from its long side and the pixel counts.
function calcSmallerSide(longestSideOfImage, pixelnumberX, pixelnumberY) {
	return longestSideOfImage * Math.min(pixelnumberX, pixelnumberY) / Math.max(pixelnumberX, pixelnumberY);
}

// Number of images needed to cover a distance with the given overlap (0 to 0.99).
function calcNumberOfImages(distance, imageLength, overlap) {
	if (!(imageLength > 0) || !(overlap >= 0 && overlap < 1)) return NaN;
	let remaining = distance - imageLength / 2;
	let count = 1;
	while (remaining >= imageLength / 2) {
		remaining -= imageLength * (1 - overlap);
		count++;
	}
	return count;
}

// Drone speed in m/s (rounded to 0.1) for a recording rate in seconds per picture.
function calcVelocity(recRate, overlap, side) {
	const length = side * (1 - overlap) / 2;
	return Math.round(length / recRate * 10) / 10;
}

// Ground sampling distance (coarser axis). Result has the unit of height.
function calcGSDFromHeight(camera, height) {
	const gsdX = height * camera.sensorX / (camera.focal * camera.pNumberX);
	const gsdY = height * camera.sensorY / (camera.focal * camera.pNumberY);
	return Math.max(gsdX, gsdY);
}

// Maximum flight height for a GSD. Result has the unit of gsd.
function calcHeightFromGSD(camera, gsd) {
	const heightFromX = gsd * camera.focal * camera.pNumberX / camera.sensorX;
	const heightFromY = gsd * camera.focal * camera.pNumberY / camera.sensorY;
	return Math.min(heightFromX, heightFromY);
}

const mean = (values) => values.reduce((sum, v) => sum + v, 0) / values.length;

// Flat x/y projection in meters around a reference point; accurate enough for areas of a few km.
function localProjection(lat0, lng0) {
	const ky = EARTH_RADIUS_M * Math.PI / 180;
	const kx = ky * Math.cos(toRad(lat0));
	return {
		toXY: (lat, lng) => [(lng - lng0) * kx, (lat - lat0) * ky],
		toLatLng: (x, y) => [lat0 + y / ky, lng0 + x / kx],
	};
}

// Even-odd test: is point [x, y] inside polygon [[x, y], ...]?
function pointInPolygon([x, y], poly) {
	let inside = false;
	for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
		const [xi, yi] = poly[i], [xj, yj] = poly[j];
		if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) inside = !inside;
	}
	return inside;
}

// Does segment a-b touch the axis-aligned rectangle? (Liang–Barsky clipping)
function segmentHitsRect([x0, y0], [x1, y1], minX, minY, maxX, maxY) {
	const dx = x1 - x0, dy = y1 - y0;
	let t0 = 0, t1 = 1;
	for (const [p, q] of [[-dx, x0 - minX], [dx, maxX - x0], [-dy, y0 - minY], [dy, maxY - y0]]) {
		if (p === 0) {
			if (q < 0) return false;
		} else {
			const t = q / p;
			if (p < 0) t0 = Math.max(t0, t); else t1 = Math.min(t1, t);
			if (t0 > t1) return false;
		}
	}
	return true;
}

// Does the axis-aligned rectangle overlap the polygon?
function rectIntersectsPolygon(minX, minY, maxX, maxY, poly) {
	return pointInPolygon([(minX + maxX) / 2, (minY + maxY) / 2], poly) ||
		poly.some((p, i) => segmentHitsRect(p, poly[(i + 1) % poly.length], minX, minY, maxX, maxY));
}

// Centers of `size`-long images covering [min, max] with the given overlap, centered on the range.
function imageCenters(min, max, size, overlap) {
	const count = calcNumberOfImages(max - min, size, overlap);
	if (!count) return [];
	const step = size * (1 - overlap);
	const start = (min + max) / 2 - step * (count - 1) / 2;
	return Array.from({ length: count }, (_, i) => start + i * step);
}

/*
Photo positions that cover a flight area, in flight order: back-and-forth lines parallel to the area's longest side.
Every photo whose footprint touches the area is kept.
arguments: FlightArea, image length along / across the flight lines [m], overlap along / across the lines (0 to 0.99)
return: { photos: [[lat, lng], ...], footprints: [[4 × [lat, lng]], ...], lines, pathLength [m] }
*/
function planPhotoPositions(area, imageAlong, imageAcross, overlapAlong, overlapAcross) {
	const lats = area.yValues, lngs = area.xValues, n = lngs.length;
	const proj = localProjection(mean(lats), mean(lngs));
	const pts = lngs.map((lng, i) => proj.toXY(lats[i], lng));

	// Rotate so the longest side lies on the x axis.
	let angle = 0, longest = -1;
	pts.forEach(([x, y], i) => {
		const [qx, qy] = pts[(i + 1) % n];
		const len = Math.hypot(qx - x, qy - y);
		if (len > longest) { longest = len; angle = Math.atan2(qy - y, qx - x); }
	});
	const cos = Math.cos(angle), sin = Math.sin(angle);
	const poly = pts.map(([x, y]) => [x * cos + y * sin, -x * sin + y * cos]);
	const toLatLng = ([x, y]) => proj.toLatLng(x * cos - y * sin, x * sin + y * cos);

	const xs = poly.map((p) => p[0]), ys = poly.map((p) => p[1]);
	const columns = imageCenters(Math.min(...xs), Math.max(...xs), imageAlong, overlapAlong);
	const rows = imageCenters(Math.min(...ys), Math.max(...ys), imageAcross, overlapAcross);
	const a = imageAlong / 2, b = imageAcross / 2;

	const photos = [], footprints = [];
	let lines = 0, pathLength = 0, last = null;
	for (const y of rows) {
		const line = columns.filter((x) => rectIntersectsPolygon(x - a, y - b, x + a, y + b, poly));
		if (!line.length) continue;
		if (lines++ % 2) line.reverse();
		for (const x of line) {
			if (last) pathLength += Math.hypot(x - last[0], y - last[1]);
			last = [x, y];
			photos.push(toLatLng([x, y]));
			footprints.push([[x - a, y - b], [x + a, y - b], [x + a, y + b], [x - a, y + b]].map(toLatLng));
		}
	}
	return { photos, footprints, lines, pathLength };
}

// --- Export ---

const round7 = (v) => Math.round(v * 1e7) / 1e7; // ~1 cm

const escapeXml = (s) => String(s).replace(/[<>&'"]/g, (c) => ({ "<": "&lt;", ">": "&gt;", "&": "&amp;", "'": "&apos;", '"': "&quot;" })[c]);

// Closed, counterclockwise ring of [lng, lat] from [[lat, lng], ...] (GeoJSON right-hand rule).
function lngLatRing(latLngs) {
	const ring = latLngs.map(([lat, lng]) => [round7(lng), round7(lat)]);
	const signedArea = ring.reduce((sum, [x, y], i) => {
		const [x2, y2] = ring[(i + 1) % ring.length];
		return sum + x * y2 - x2 * y;
	}, 0);
	if (signedArea < 0) ring.reverse();
	return [...ring, ring[0]];
}

const areaLatLngs = (area) => area.yValues.map((lat, i) => [lat, area.xValues[i]]);

/*
Flight plan as a GeoJSON FeatureCollection: flight area, flight path, photo points and photo footprints.
arguments: FlightArea, result of planPhotoPositions, summary properties (must contain height_agl_m)
*/
function flightPlanToGeoJSON(area, plan, info) {
	const position = ([lat, lng]) => [round7(lng), round7(lat)];
	const feature = (geometry, properties) => ({ type: "Feature", geometry, properties });
	const features = [feature({ type: "Polygon", coordinates: [lngLatRing(areaLatLngs(area))] }, { name: "Flight area", ...info })];
	if (plan.photos.length > 1) {
		features.push(feature({ type: "LineString", coordinates: plan.photos.map(position) },
			{ name: "Flight path", height_agl_m: info.height_agl_m, length_m: Math.round(plan.pathLength) }));
	}
	plan.photos.forEach((p, i) => features.push(feature({ type: "Point", coordinates: position(p) },
		{ name: `Photo ${i + 1}`, photo: i + 1, height_agl_m: info.height_agl_m })));
	plan.footprints.forEach((f, i) => features.push(feature({ type: "Polygon", coordinates: [lngLatRing(f)] },
		{ name: `Footprint ${i + 1}`, photo: i + 1 })));
	return { type: "FeatureCollection", features };
}

/*
Flight plan as KML. The flight path and photo points are at the flight height above ground.
arguments: FlightArea, result of planPhotoPositions, summary properties (must contain height_agl_m)
*/
function flightPlanToKML(area, plan, info) {
	const h = info.height_agl_m;
	const polygon = (latLngs) => "<Polygon><tessellate>1</tessellate><outerBoundaryIs><LinearRing><coordinates>" +
		lngLatRing(latLngs).map(([lng, lat]) => `${lng},${lat},0`).join(" ") +
		"</coordinates></LinearRing></outerBoundaryIs></Polygon>";
	const airborne = (latLngs) => latLngs.map(([lat, lng]) => `${round7(lng)},${round7(lat)},${h}`).join(" ");
	const placemark = (name, style, geometry, description = "") =>
		`<Placemark><name>${escapeXml(name)}</name>${description && `<description>${escapeXml(description)}</description>`}` +
		`<styleUrl>#${style}</styleUrl>${geometry}</Placemark>`;
	const summary = Object.entries(info).map(([key, value]) => `${key}: ${value}`).join("\n");

	return [
		'<?xml version="1.0" encoding="UTF-8"?>',
		'<kml xmlns="http://www.opengis.net/kml/2.2"><Document>',
		"<name>planUav flight plan</name>",
		`<description>${escapeXml(summary)}</description>`,
		'<Style id="area"><LineStyle><color>fffe642e</color><width>3</width></LineStyle><PolyStyle><color>660f0f0f</color></PolyStyle></Style>',
		'<Style id="path"><LineStyle><color>ff003dff</color><width>2</width></LineStyle></Style>',
		'<Style id="photo"><IconStyle><color>ff003dff</color><scale>0.5</scale>' +
			"<Icon><href>https://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle>" +
			"<LabelStyle><scale>0</scale></LabelStyle></Style>",
		'<Style id="footprint"><LineStyle><color>ff00b3ff</color><width>1</width></LineStyle><PolyStyle><color>1400b3ff</color></PolyStyle></Style>',
		placemark("Flight area", "area", polygon(areaLatLngs(area)), summary),
		plan.photos.length > 1 ? placemark("Flight path", "path",
			`<LineString><altitudeMode>relativeToGround</altitudeMode><coordinates>${airborne(plan.photos)}</coordinates></LineString>`,
			`${Math.round(plan.pathLength)} m at ${h} m above ground`) : "",
		"<Folder><name>Photos</name>",
		...plan.photos.map((p, i) => placemark(`Photo ${i + 1}`, "photo",
			`<Point><altitudeMode>relativeToGround</altitudeMode><coordinates>${airborne([p])}</coordinates></Point>`)),
		"</Folder>",
		"<Folder><name>Footprints</name><visibility>0</visibility>",
		...plan.footprints.map((f, i) => placemark(`Footprint ${i + 1}`, "footprint", polygon(f))),
		"</Folder>",
		"</Document></kml>",
	].join("\n");
}

// Camera presets: real (not 35 mm equivalent) focal length and sensor size in mm, full image size in pixels.
const CAMERA_PRESETS = {
	"DJI Phantom 4": { focal: 3.61, pNumberX: 4000, pNumberY: 3000, sensorX: 6.17, sensorY: 4.63 },
	"DJI Phantom 4 Pro / RTK (3:2)": { focal: 8.8, pNumberX: 5472, pNumberY: 3648, sensorX: 13.2, sensorY: 8.8 },
	"DJI Mavic 3 Enterprise": { focal: 12.29, pNumberX: 5280, pNumberY: 3956, sensorX: 17.42, sensorY: 13.05 },
	"DJI Zenmuse P1 (24 mm lens)": { focal: 24, pNumberX: 8192, pNumberY: 5460, sensorX: 35.9, sensorY: 24 },
	"DJI Zenmuse P1 (35 mm lens)": { focal: 35, pNumberX: 8192, pNumberY: 5460, sensorX: 35.9, sensorY: 24 },
	"senseFly S.O.D.A.": { focal: 10.6, pNumberX: 5472, pNumberY: 3648, sensorX: 13.2, sensorY: 8.8 },
	"Sony RX1R II (WingtraOne, eBee)": { focal: 35, pNumberX: 7952, pNumberY: 5304, sensorX: 35.9, sensorY: 24 },
	"MicaSense RedEdge-MX (per band)": { focal: 5.4, pNumberX: 1280, pNumberY: 960, sensorX: 4.8, sensorY: 3.6 },
	// 15 mm lens: matches Trimble's published 2.4 cm GSD at the 75 m minimum flight height
	"Trimble UX5": { focal: 15, pNumberX: 4912, pNumberY: 3264, sensorX: 23.5, sensorY: 15.6 },
};
