# NEW FILE — Added in Phase 2 (Limelight-guided ball collection command)
#
# Used as a named command "LLCollect" in PathPlanner autonomous routines.
# When scheduled:
#   1. Switches Limelight to ball-detection pipeline (Pipeline 1)
#   2. While a ball is detected, drives toward it (using tx to steer) and
#      runs the intake and bed motors.
#   3. Ends after kAutoCollectTime seconds (read from SmartDashboard) OR
#      when manually cancelled by PathPlanner.
#   4. On end: switches Limelight back to AprilTag pipeline and stops intake/bed.

import wpilib
import commands2
from wpimath.kinematics import ChassisSpeeds

from constants import LimelightConstants, PathPlannerConstants


class LLCollect(commands2.Command):
    # Proportional gain: tx degrees -> drive rotation output
    _kRotP = 0.03
    # Forward drive speed while collecting
    _kForwardSpeed = 0.3

    def __init__(self, limelight, driveSubsystem, intake) -> None:
        """
        :param limelight:      LimelightSubsystem instance
        :param driveSubsystem: DriveSubsystem instance
        :param intake:         Intake subsystem instance
        """
        super().__init__()
        self._limelight = limelight
        self._drive = driveSubsystem
        self._intake = intake
        self._timer = wpilib.Timer()
        self._collectTime = PathPlannerConstants.kAutoCollectTimeDefault
        self.addRequirements(driveSubsystem, intake)

    def initialize(self) -> None:
        # Switch to ball-detection pipeline
        self._limelight.useBallDetectorPipeline()
        # Read collect time from SmartDashboard so it can be adjusted without redeploying
        self._collectTime = wpilib.SmartDashboard.getNumber(
            "Auto/CollectTime", PathPlannerConstants.kAutoCollectTimeDefault
        )
        self._timer.restart()
        # Start intake and bed immediately
        self._intake.startIntake(0.7)
        self._intake.startBed(0.5)

    def execute(self) -> None:
        if self._limelight.hasTarget():
            # Steer toward ball: tx > 0 means ball is to the right → turn right (negative omega)
            rotation = -self._limelight.getTX() * self._kRotP
            # Drive forward toward the ball
            self._drive.driveRobotRelative(
                ChassisSpeeds(self._kForwardSpeed, 0.0, rotation)
            )
        else:
            # No ball visible — drive slowly forward to search
            self._drive.driveRobotRelative(
                ChassisSpeeds(self._kForwardSpeed * 0.5, 0.0, 0.0)
            )

    def end(self, interrupted: bool) -> None:
        # Stop all motion
        self._drive.driveRobotRelative(ChassisSpeeds(0.0, 0.0, 0.0))
        # Stop intake and bed
        self._intake.stopIntake()
        self._intake.stopBed()
        # Switch back to AprilTag pipeline for field localization
        self._limelight.useAprilTagPipeline()

    def isFinished(self) -> bool:
        return self._timer.hasElapsed(self._collectTime)
