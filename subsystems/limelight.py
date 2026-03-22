# NEW FILE — Added in Phase 2 (Limelight 3G vision integration)
#
# Reads vision data from the Limelight 3G via NetworkTables.
# Provides:
#   - tx/ty/tv/ta for target tracking
#   - botpose_wpiblue for AprilTag-based field localization
#   - Distance and shooter RPM calculation from target height geometry
#   - Pipeline switching (AprilTag vs ball detection)
#   - Pose estimator fusion via updateOdometry()

import math

import ntcore
import commands2
import wpilib
from wpimath.geometry import Pose2d, Rotation2d

from constants import LimelightConstants


class LimelightSubsystem(commands2.Subsystem):
    def __init__(self) -> None:
        super().__init__()
        self.setName("Limelight")

        nt = ntcore.NetworkTableInstance.getDefault()
        self._table = nt.getTable(LimelightConstants.kCameraName)

        # Subscribe to all needed entries; defaults are "no target" safe values
        self._tx       = self._table.getDoubleTopic("tx").subscribe(0.0)
        self._ty       = self._table.getDoubleTopic("ty").subscribe(0.0)
        self._tv       = self._table.getDoubleTopic("tv").subscribe(0.0)
        self._ta       = self._table.getDoubleTopic("ta").subscribe(0.0)
        self._botpose  = self._table.getDoubleArrayTopic("botpose_wpiblue").subscribe([])

        # Publisher for pipeline selection
        self._pipeline = self._table.getDoubleTopic("pipeline").publish()
        self._pipeline.set(LimelightConstants.kAprilTagPipeline)

    # ── Basic target data ────────────────────────────────────────────────────

    def getTX(self) -> float:
        """Horizontal angle to target in degrees (positive = target right of crosshair)."""
        return self._tx.get()

    def getTY(self) -> float:
        """Vertical angle to target in degrees (positive = target above crosshair)."""
        return self._ty.get()

    def hasTarget(self) -> bool:
        """True when Limelight sees at least one valid target."""
        return self._tv.get() >= 1.0

    def getTA(self) -> float:
        """Target area as a percentage of the image (0.0–100.0)."""
        return self._ta.get()

    # ── Pose estimation (AprilTag pipeline only) ─────────────────────────────

    def getBotPoseEstimate(self):
        """Return (Pose2d, timestamp_seconds) from AprilTag botpose, or None.

        Uses botpose_wpiblue which is in WPILib blue-alliance field coordinates,
        matching SwerveDrive4PoseEstimator's coordinate convention.
        """
        values = self._botpose.get()
        # botpose_wpiblue: [x, y, z, roll, pitch, yaw_deg, total_latency_ms, ...]
        if len(values) < 7:
            return None
        x, y, yaw_deg = values[0], values[1], values[5]
        latency_ms = values[6]
        # Subtract pipeline latency so the timestamp reflects when the image was captured
        timestamp = (
            wpilib.Timer.getFPGATimestamp() - latency_ms / 1000.0
        )
        pose = Pose2d(x, y, Rotation2d.fromDegrees(yaw_deg))
        return (pose, timestamp)

    def updateOdometry(self, driveSubsystem) -> None:
        """Fuse Limelight pose into the drive pose estimator when a target is visible.

        Call this from DriveSubsystem.periodic() after setting the limelight reference.
        Only fuses when on the AprilTag pipeline and a target is detected.
        """
        if not self.hasTarget():
            return
        estimate = self.getBotPoseEstimate()
        if estimate is None:
            return
        pose, timestamp = estimate
        driveSubsystem.addVisionMeasurement(pose, timestamp)

    # ── Distance and shooter RPM ─────────────────────────────────────────────

    def getDistanceToTarget(self) -> float:
        """Estimate distance to the hub target in meters using ty and camera geometry.

        Returns 0.0 if no target is visible.
        """
        if not self.hasTarget():
            return 0.0
        angle_rad = (
            LimelightConstants.kCameraPitchRadians
            + math.radians(self.getTY())
        )
        if angle_rad <= 0:
            return 0.0
        return (
            (LimelightConstants.kTargetHeightMeters - LimelightConstants.kCameraHeightMeters)
            / math.tan(angle_rad)
        )

    def getShooterRPM(self) -> float:
        """Interpolate required shooter RPM from the distance→RPM lookup table.

        Returns the nearest table value if distance is out of range.
        Returns 0.0 if no target is visible.
        """
        if not self.hasTarget():
            return 0.0
        distance = self.getDistanceToTarget()
        table = LimelightConstants.kShooterRPMTable
        keys = sorted(table.keys())
        if distance <= keys[0]:
            return table[keys[0]]
        if distance >= keys[-1]:
            return table[keys[-1]]
        for i in range(len(keys) - 1):
            d0, d1 = keys[i], keys[i + 1]
            if d0 <= distance <= d1:
                t = (distance - d0) / (d1 - d0)
                return table[d0] + t * (table[d1] - table[d0])
        return 0.0

    def getTurretAdjustment(self) -> float:
        """Return tx — the degrees the turret needs to rotate to center the target.

        Multiply by TurretConstants.kAimKp to get a motor output fraction.
        Returns 0.0 if no target.
        """
        return self.getTX() if self.hasTarget() else 0.0

    # ── Pipeline control ─────────────────────────────────────────────────────

    def setPipeline(self, index: int) -> None:
        """Switch the Limelight to the given pipeline index."""
        self._pipeline.set(float(index))

    def useAprilTagPipeline(self) -> None:
        self.setPipeline(LimelightConstants.kAprilTagPipeline)

    def useBallDetectorPipeline(self) -> None:
        self.setPipeline(LimelightConstants.kBallDetectorPipeline)

    # ── Periodic telemetry ───────────────────────────────────────────────────

    def periodic(self) -> None:
        wpilib.SmartDashboard.putBoolean("LL/hasTarget", self.hasTarget())
        wpilib.SmartDashboard.putNumber("LL/tx", self.getTX())
        wpilib.SmartDashboard.putNumber("LL/ty", self.getTY())
        wpilib.SmartDashboard.putNumber("LL/distance_m", self.getDistanceToTarget())
        wpilib.SmartDashboard.putNumber("LL/shooterRPM", self.getShooterRPM())
