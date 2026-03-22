PathPlanner Autonomous Files
============================

ThreePosAuto.auto — Placeholder skeleton. Edit in PathPlanner GUI.

  Sequence:
    1. Drive to ToShoot1 (waypoint — define in PathPlanner GUI)
    2. Run "Shoot" (1s spin-up then indexer; time set by SmartDashboard "Auto/ShootTime")
    3. Drive to ToCollect (waypoint — define in PathPlanner GUI)
    4. Run "LLCollect" (Limelight-guided ball collection; time set by "Auto/CollectTime")
    5. Drive back to ToShoot1
    6. Run "Shoot" again

To set up:
  1. Open PathPlanner desktop app, open this project folder.
  2. Create path files: ToShoot1.path, ToCollect.path
     - Set waypoints to the actual field positions for your alliance.
  3. Edit ThreePosAuto.auto to match your preferred sequence.
  4. Deploy to robot: robotpy deploy

SmartDashboard adjustable values (no redeploy needed):
  Auto/ShootTime   — seconds to shoot at each position (default: 3.0)
  Auto/CollectTime — seconds for LLCollect phase (default: 4.0)
