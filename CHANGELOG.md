# Changelog

- Switch station simulation hand collision to the contact-only G20/L25 v1c cooked pieces with the existing PBR visuals. Contact results recorded before this geometry version are superseded.

- Start the twin on its first pane click, then use the shared camera-pane enlarge/restore behavior while starting or live; serialize twin startup with session teardown.

- Filter Input choices by console mode and refuse incompatible real-backend sources before starting a controller. Real robot mode explicitly admits ROS 2, UDP teleop, and replay; undeclared plugin sources remain simulation-only.

- Hold auxiliary views and their unchanged encoders for ten minutes after the last control subscriber disconnects; release on expiry, explicit unsubscribe, or session stop.
- Show focused concept-panel arms and hands with a silhouette envelope in the focus color, preserving keyboard visibility and part state fills.

- Keep auxiliary views connected for ten minutes after page hide and retain unchanged encoder channels and stream IDs across subscription changes.

- Scale live stream bitrate to actual encoded pixels and fps at the main stream's quality per pixel; preserve bitrate overrides, a 50 ms buffer duration, and select the lowest admitting H.264 level after resize.

- Account for SAPIEN collection and render steps with exact rational requested time and integer ticks; carry fractional durations, allow zero substeps for tiny durations, and preserve numeric snapshot fields with rational recovery on restore.

- Allocate a hardware stream per subscribed auxiliary view; merge only overflow into a final atlas, promote views every five seconds when sessions free up, re-probe stale ceilings every 60 seconds, and convert atlas frames to RGB once before pane crops.

- Render live auxiliary tiles at pane device-pixel sizes, capped at 960×540; debounce resize requests, honor the largest subscriber, and restart mixed-size atlases at a key frame without changing offline camera sizes.

- Pack auxiliary video atlases to subscribed views while retaining native tile pixels; restart encoding and reconfigure browser decoding at key-frame size changes.

- Remove committed mutation hooks; keep ordinary pane tests loading unmodified source and reserve deliberate-break checks for temporary acceptance work with results in reports.
- Add shell-owned Enlarge/Restore controls to every grid pane, preserve module interactions and mounted state, and expose optional layout state subscriptions to pane modules.
- Admit replay/autopilot and live arm goals before the shared speed ramp and client filter; freeze submitted references during gate holds, retain exact accepted live goals, and attribute joint-bound violations to the affected side. Expose accepted goals, submitted commands, and filtered drive references separately in existing motion diagnostics.

- Add backend-owned recording, action, status, and deferred-view hooks for the private real robot mode; retain the shared input/controller chain and add nullable RW-R observations, camera PNGs, and real recording integrity checks. Route the main real camera and preserve selected input when a part click starts a session.
- Submit auxiliary camera exposures together, publish their scene once per atlas, and composite raster backgrounds on the GPU without segmentation readback; add opt-in mmap/NVENC/WebSocket frame-rate measurement without video decoding on the client.

- Rename the gamepad task to `xbox_gamepad_v3_4` and follow fixture v3.4.0 with its aluminum base, lower-column flange, and base hardware; retain placement and the 13-proxy collision policy, add deterministic fixture derivation, and document frozen-episode replay limits.

- Activate declared workspace limits in sessions: accept documented null constraints, pass the complete runtime scene to the loader, and fail startup clearly on invalid or missing declared files; show limits as disabled for undeclared workbenches and frozen episode replays.
- Add Chinese glove-recording prompts (`collection.glove_prompt_language: zh`); speech picks a voice matching the prompt language.

- Remove the Remote switch from the collection page; remote writes are enabled by default (`--disable-remote-control` restores page-only writes).
- Receive LinkerTA arm commands on ROS 2 Humble (no MessageInfo) with a per-message publisher check, and select the first replay file when the server has no default.

- Remove the session Duration field from the collection page (the HTTP/CLI `duration_s` parameter remains), and record `stopped_by: duration_limit` on an episode whose recording was ended by that session length, shown in the episode list.

## Unreleased — R6 public release surface

- Replace arm takeover text with an SVG arm/hand state panel and independent HAND L/R and ARM L/R input lights; remove core CAM 3 arm banners/speech and record intermediate input states in a bounded session journal. Include a station-only silhouette generator and a clearly marked placeholder; simulation part clicks remain inactive.

- Add static `dexstation task validate` checks and JSON diagnostics, the installed `dexstation-ctl` client with its compatible script wrapper, and an independently packaged minimal task example.
- Organize user, developer, and API documentation with legacy links, document the existing Python exports and format inventory, and check relative Markdown links.

- Keep collection session settings visible inline in a compact, accessible header with a colored session chip, prominent red recording state, icon view toggles, and one stream status strip.

- Display live arm mapping acceptance directly with commanded references and target collision/angle diagnostics; remove alignment rules and guidance, and explicitly disable sweep/path/travel checks for live mapping while preserving the default mapper behavior and threshold-free v3 profile.

- Add live shape-based arm mapping, pose-space matching and certified capture, part-aware rejection, takeover telemetry, and the simulation Arm takeover pane with provisional v2 thresholds.

## 0.1.0 — initial public release

- Simulation collection runtime, local web console, layered recording, recovery, and stable plugin interfaces.
- LinkerTA + Manus anatomical input and simulated AR5 0.8 + G20 reference bench examples.
- Empty, cube, and gamepad tasks with separately acquired external assets. Real-robot mode is not included.

- Centralize mechanical command limits, hand payload mass, and arm impedance in
  the workbench, with Python reads and a `/api/v1/config` mechanics snapshot.
  Scale hand masses/inertias proportionally and derive simulation arm damping
  from the scaled model at its composed initial pose. Downstream algorithms must
  migrate their own limit margins to the mechanics interface.
