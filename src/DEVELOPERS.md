# Build a ZABOF module • API 1

Download http://127.0.0.1:8765/Clearance.zabof or copy the example below. Edit it in a text editor and save as UTF-8 JSON with a .zabof or .json extension. No server changes, build step or restart required.

```json
{
  "api": 1,
  "id": "myteam.room",
  "name": "Room Watch",
  "author": "My team",
  "version": "1.0.0",
  "description": "Show the temperature in Fahrenheit and flag high humidity.",
  "cards": [
    {"label": "Temperature", "value": ["+", ["*", "temperature_c", 1.8], 32], "unit": "°F"},
    {"label": "Humidity", "value": "humidity_pct", "unit": "%"}
  ],
  "rules": [
    {"when": [">", "humidity_pct", 60], "level": "warning", "message": "High humidity"}
  ]
}
```

1. Open http://127.0.0.1:8765/modules and choose Import module.
2. Pick the file. Review the publisher, version, sensor list, number of cards and rules. Author names are self-declared.
3. Choose Install module. Installation leaves the active task alone. Select Activate to switch to the new panel. This clears motion commands and any selected follow target.
4. For the Clearance Watch sample, reset the scene and add a barrier. Watch the warning change. Remove the barrier before resuming other tasks.
5. Share your .zabof file directly. Each operator imports their own local copy. Keep a backup. To upgrade, remove the old version first, then import the new file. Installation persists in installed_modules.json. Startup always uses standby.

## Inputs

- front_m is the forward range in metres within the narrow stop corridor, capped at 6.
- left_m and right_m are minimum distances from the downsampled left and right halves of the front scan.
- temperature_c and humidity_pct are simulated environment readings. Use pm25_ug_m3 for simulated fine particulate concentration in µg/m³.
- people and objects are per-frame counts of YOLO person detections and all detections, including people. Either input enables the detector for the active module.

## Programming model

A value is a sensor name, a finite numeric constant up to 1,000,000 in magnitude, or [operator, left, right]. Nest up to six operators. Supported operators are + - * / min max < <= > >= and or. A comparison produces true or false. Rules run in order. The first true condition displays its message as info or warning. If none match the panel displays Monitoring. Missing data and division by zero produce an unavailable reading. A rule with an unavailable condition displays a warning.

Packages are limited to 32 KiB. Use one to four cards, zero to eight rules and at least one sensor. The metadata fields and exact nested fields shown above are required. IDs have two dot-separated parts, each starting with a lowercase letter and continuing with lowercase letters, digits or hyphens. Choose a unique name and ID. Maximum lengths are 48 characters for id, 40 for name, 50 for author, 160 for description, 32 for label, 12 for unit and 96 for message. Use a three-part numeric version. Up to 64 installed modules including built-ins.

API 1 is for live read-only sensor calculations, indicators and alerts. Packages cannot run scripts, request network access, access raw images, change modes or issue motor commands. A warning displays information only. It does not override the robot's motion controls.

