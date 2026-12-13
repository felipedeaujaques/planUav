# planUav
JS library for browser-based drone flight planning.

Open `index.html` in a browser. No build step, no API keys. The map uses [Leaflet](https://leafletjs.com/) with free basemaps: OpenStreetMap and Sentinel-2 cloudless 2016 by EOX (CC BY 4.0, 10 m resolution).

Features:
- Draw a 4-corner polygon that covers the flight area
- Calculate the maximum height for a desired ground resolution (GSD), or the GSD for a fixed height
- Calculate the number of pictures (horizontally and vertically) needed to cover the area
- Calculate the maximum drone speed for sufficient coverage
- Show the flight plan on the map: photo positions, the back-and-forth flight path and each photo's footprint (`planPhotoPositions` in `flyLib.js`)
- Export the flight plan as KML (Google Earth, path and photos at flight height) or GeoJSON (QGIS, geojson.io and others)
- Camera presets for common mapping cameras (DJI Phantom 4 / 4 Pro / RTK, Mavic 3 Enterprise, Zenmuse P1, senseFly S.O.D.A., Sony RX1R II, MicaSense RedEdge-MX, Trimble UX5)

`flyLib.js` holds the calculations and has no dependencies. Take care of units: the functions expect focal length and sensor size in the same unit.
