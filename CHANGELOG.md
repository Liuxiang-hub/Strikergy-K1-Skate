# Changelog

## v2026.11.30

First public release.

- Policies (the weights installed on the real robot): sit-down and foot lifts, kip-up on skates, hands-behind hourglass
  forward and backward, speed skating; plus a barefoot standing policy that only stands in place.
- Joint program run5_crawl with the skate modes and the launcher with the real-robot skate settings.
  The skate steps work from the Booster remote (D-pad, LB, RB) as well as from the web App. The App keeps its full menu;
  buttons of features not in this package (crawl, barefoot get-up, backflips, stairs, ball ...) do nothing, nor do Y and L2.
  Modes without a model switch themselves off at start-up.
  Passwords, hotspot names and robot names removed; sudo and camera-board passwords now come from environment variables.
- Sit-down: both elbow-yaw joints go soft while sitting on the hands (right elbow motor overheated on the robot, 11-28).
- Deploy-simulation checks: 8 runs (sit-down with weak ankles, kip-up with a landing push and weak ankles, hands-behind skating, speed skating), all pass.
- Two inline skates for sale, V1 Gaibang and V2 DragonTeeth: product notes and renders (the designs are not open source).
