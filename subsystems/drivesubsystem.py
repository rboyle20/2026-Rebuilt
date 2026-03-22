#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math
import typing

import wpilib

from commands2 import Subsystem
from wpimath.filter import SlewRateLimiter
from wpimath.geometry import Pose2d, Rotation2d
from wpimath.kinematics import (
    ChassisSpeeds,
    SwerveModuleState,
    SwerveDrive4Kinematics,
    # ─── ADDED: Phase 2 — upgraded from SwerveDrive4Odometry for vision fusion ─
    SwerveDrive4PoseEstimator,
    # ─────────────────────────────────────────────────────────────────────────
)

from constants import DriveConstants
import swerveutils
from .maxswervemodule import MAXSwerveModule


class DriveSubsystem(Subsystem):
    def __init__(self) -> None:
        super().__init__()

        # Create MAXSwerveModules
        self.frontLeft = MAXSwerveModule(
            DriveConstants.kFrontLeftDrivingCanId,
            DriveConstants.kFrontLeftTurningCanId,
            DriveConstants.kFrontLeftChassisAngularOffset,
        )

        self.frontRight = MAXSwerveModule(
            DriveConstants.kFrontRightDrivingCanId,
            DriveConstants.kFrontRightTurningCanId,
            DriveConstants.kFrontRightChassisAngularOffset,
        )

        self.rearLeft = MAXSwerveModule(
            DriveConstants.kRearLeftDrivingCanId,
            DriveConstants.kRearLeftTurningCanId,
            DriveConstants.kBackLeftChassisAngularOffset,
        )

        self.rearRight = MAXSwerveModule(
            DriveConstants.kRearRightDrivingCanId,
            DriveConstants.kRearRightTurningCanId,
            DriveConstants.kBackRightChassisAngularOffset,
        )

        # The gyro sensor
        self.gyro = wpilib.ADIS16448_IMU()

        # Slew rate filter variables for controlling lateral acceleration
        self.currentRotation = 0.0
        self.currentTranslationDir = 0.0
        self.currentTranslationMag = 0.0

        self.magLimiter = SlewRateLimiter(DriveConstants.kMagnitudeSlewRate)
        self.rotLimiter = SlewRateLimiter(DriveConstants.kRotationalSlewRate)
        self.prevTime = wpilib.Timer.getFPGATimestamp()

        # ─── ADDED: Phase 2 — SwerveDrive4PoseEstimator replaces SwerveDrive4Odometry.
        # API is identical (update/getPose/resetPosition all work the same way).
        # Adds addVisionMeasurement() for Limelight pose fusion.
        self.odometry = SwerveDrive4PoseEstimator(
            DriveConstants.kDriveKinematics,
            Rotation2d.fromDegrees(self.gyro.getAngle()),
            (
                self.frontLeft.getPosition(),
                self.frontRight.getPosition(),
                self.rearLeft.getPosition(),
                self.rearRight.getPosition(),
            ),
            Pose2d(),
        )

        # Late-bound Limelight reference; set from RobotContainer after construction.
        self._limelight = None
        # ─────────────────────────────────────────────────────────────────────

        # ─── ADDED: Phase 2 — configure PathPlanner AutoBuilder ──────────────
        from pathplannerlib.auto import AutoBuilder
        from pathplannerlib.config import (
            HolonomicPathFollowerConfig,
            PIDConstants,
            ReplanningConfig,
        )
        from constants import PathPlannerConstants

        AutoBuilder.configureHolonomic(
            self.getPose,
            self.resetOdometry,
            self.getChassisSpeeds,
            self.driveRobotRelative,
            HolonomicPathFollowerConfig(
                PIDConstants(
                    PathPlannerConstants.kTranslationP,
                    PathPlannerConstants.kTranslationI,
                    PathPlannerConstants.kTranslationD,
                ),
                PIDConstants(
                    PathPlannerConstants.kRotationP,
                    PathPlannerConstants.kRotationI,
                    PathPlannerConstants.kRotationD,
                ),
                DriveConstants.kMaxSpeedMetersPerSecond,
                # Drive base radius = distance from robot center to furthest module
                math.hypot(
                    DriveConstants.kWheelBase / 2,
                    DriveConstants.kTrackWidth / 2,
                ),
                ReplanningConfig(),
            ),
            # Mirror paths for Red alliance (field is symmetric)
            lambda: (
                wpilib.DriverStation.getAlliance()
                == wpilib.DriverStation.Alliance.kRed
            ),
            self,  # this subsystem is required by all path-following commands
        )
        # ─────────────────────────────────────────────────────────────────────

    def periodic(self) -> None:
        # Update the odometry in the periodic block
        self.odometry.update(
            Rotation2d.fromDegrees(self.gyro.getAngle()),
            (
                self.frontLeft.getPosition(),
                self.frontRight.getPosition(),
                self.rearLeft.getPosition(),
                self.rearRight.getPosition(),
            ),
        )
        # ─── ADDED: Phase 2 — fuse Limelight pose estimate when available ────
        if self._limelight is not None:
            self._limelight.updateOdometry(self)
        # ─────────────────────────────────────────────────────────────────────

    def getPose(self) -> Pose2d:
        """Returns the currently-estimated pose of the robot.

        :returns: The pose.
        """
        return self.odometry.getPose()

    def resetOdometry(self, pose: Pose2d) -> None:
        """Resets the odometry to the specified pose.

        :param pose: The pose to which to set the odometry.

        """
        self.odometry.resetPosition(
            Rotation2d.fromDegrees(self.gyro.getAngle()),
            (
                self.frontLeft.getPosition(),
                self.frontRight.getPosition(),
                self.rearLeft.getPosition(),
                self.rearRight.getPosition(),
            ),
            pose,
        )

    def drive(
        self,
        xSpeed: float,
        ySpeed: float,
        rot: float,
        fieldRelative: bool,
        rateLimit: bool,
        # ─── ADDED: Phase 1 — diamond drive mode ─────────────────────────────
        diamondMode: bool = False,
        # ─────────────────────────────────────────────────────────────────────
    ) -> None:
        """Method to drive the robot using joystick info.

        :param xSpeed:        Speed of the robot in the x direction (forward).
        :param ySpeed:        Speed of the robot in the y direction (sideways).
        :param rot:           Angular rate of the robot.
        :param fieldRelative: Whether the provided x and y speeds are relative to the
                              field.
        :param rateLimit:     Whether to enable rate limiting for smoother control.
        :param diamondMode:   When True, rotates the drive reference frame 45 deg so
                              the front-right corner leads (for crossing the bump).
        """

        xSpeedCommanded = xSpeed
        ySpeedCommanded = ySpeed

        if rateLimit:
            # Convert XY to polar for rate limiting
            inputTranslationDir = math.atan2(ySpeed, xSpeed)
            inputTranslationMag = math.hypot(xSpeed, ySpeed)

            # Calculate the direction slew rate based on an estimate of the lateral acceleration
            if self.currentTranslationMag != 0.0:
                directionSlewRate = abs(
                    DriveConstants.kDirectionSlewRate / self.currentTranslationMag
                )
            else:
                directionSlewRate = 500.0
                # some high number that means the slew rate is effectively instantaneous

            currentTime = wpilib.Timer.getFPGATimestamp()
            elapsedTime = currentTime - self.prevTime
            angleDif = swerveutils.angleDifference(
                inputTranslationDir, self.currentTranslationDir
            )
            if angleDif < 0.45 * math.pi:
                self.currentTranslationDir = swerveutils.stepTowardsCircular(
                    self.currentTranslationDir,
                    inputTranslationDir,
                    directionSlewRate * elapsedTime,
                )
                self.currentTranslationMag = self.magLimiter.calculate(
                    inputTranslationMag
                )

            elif angleDif > 0.85 * math.pi:
                # some small number to avoid floating-point errors with equality checking
                # keep currentTranslationDir unchanged
                if self.currentTranslationMag > 1e-4:
                    self.currentTranslationMag = self.magLimiter.calculate(0.0)
                else:
                    self.currentTranslationDir = swerveutils.wrapAngle(
                        self.currentTranslationDir + math.pi
                    )
                    self.currentTranslationMag = self.magLimiter.calculate(
                        inputTranslationMag
                    )

            else:
                self.currentTranslationDir = swerveutils.stepTowardsCircular(
                    self.currentTranslationDir,
                    inputTranslationDir,
                    directionSlewRate * elapsedTime,
                )
                self.currentTranslationMag = self.magLimiter.calculate(0.0)

            self.prevTime = currentTime

            xSpeedCommanded = self.currentTranslationMag * math.cos(
                self.currentTranslationDir
            )
            ySpeedCommanded = self.currentTranslationMag * math.sin(
                self.currentTranslationDir
            )
            self.currentRotation = self.rotLimiter.calculate(rot)

        else:
            self.currentRotation = rot

        # Convert the commanded speeds into the correct units for the drivetrain
        xSpeedDelivered = xSpeedCommanded * DriveConstants.kMaxSpeedMetersPerSecond
        ySpeedDelivered = ySpeedCommanded * DriveConstants.kMaxSpeedMetersPerSecond
        rotDelivered = self.currentRotation * DriveConstants.kMaxAngularSpeed

        # ─── ADDED: Phase 1 — diamond mode offsets heading 45° so FR corner leads
        headingDeg = self.gyro.getAngle()
        if diamondMode:
            headingDeg += 45.0
        # ─────────────────────────────────────────────────────────────────────

        swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(
            ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeedDelivered,
                ySpeedDelivered,
                rotDelivered,
                Rotation2d.fromDegrees(headingDeg),
            )
            if fieldRelative
            else ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered)
        )
        fl, fr, rl, rr = SwerveDrive4Kinematics.desaturateWheelSpeeds(
            swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond
        )
        self.frontLeft.setDesiredState(fl)
        self.frontRight.setDesiredState(fr)
        self.rearLeft.setDesiredState(rl)
        self.rearRight.setDesiredState(rr)

    def setX(self) -> None:
        """Sets the wheels into an X formation to prevent movement."""
        self.frontLeft.setDesiredState(SwerveModuleState(0, Rotation2d.fromDegrees(45)))
        self.frontRight.setDesiredState(
            SwerveModuleState(0, Rotation2d.fromDegrees(-45))
        )
        self.rearLeft.setDesiredState(SwerveModuleState(0, Rotation2d.fromDegrees(-45)))
        self.rearRight.setDesiredState(SwerveModuleState(0, Rotation2d.fromDegrees(45)))

    def setModuleStates(
        self,
        desiredStates: typing.Tuple[
            SwerveModuleState, SwerveModuleState, SwerveModuleState, SwerveModuleState
        ],
    ) -> None:
        """Sets the swerve ModuleStates.

        :param desiredStates: The desired SwerveModule states.
        """
        fl, fr, rl, rr = SwerveDrive4Kinematics.desaturateWheelSpeeds(
            desiredStates, DriveConstants.kMaxSpeedMetersPerSecond
        )
        self.frontLeft.setDesiredState(fl)
        self.frontRight.setDesiredState(fr)
        self.rearLeft.setDesiredState(rl)
        self.rearRight.setDesiredState(rr)

    def resetEncoders(self) -> None:
        """Resets the drive encoders to currently read a position of 0."""
        self.frontLeft.resetEncoders()
        self.rearLeft.resetEncoders()
        self.frontRight.resetEncoders()
        self.rearRight.resetEncoders()

    def zeroHeading(self) -> None:
        """Zeroes the heading of the robot."""
        self.gyro.reset()

    def getHeading(self) -> float:
        """Returns the heading of the robot.

        :returns: the robot's heading in degrees, from -180 to 180
        """
        return Rotation2d.fromDegrees(self.gyro.getAngle()).degrees()

    def getTurnRate(self) -> float:
        """Returns the turn rate of the robot.

        :returns: The turn rate of the robot, in degrees per second
        """
        return self.gyro.getRate() * (-1.0 if DriveConstants.kGyroReversed else 1.0)

    # ─── ADDED: Phase 2 — PathPlanner and vision methods ─────────────────────

    def getChassisSpeeds(self) -> ChassisSpeeds:
        """Returns current robot-relative chassis speeds (required by PathPlanner)."""
        return DriveConstants.kDriveKinematics.toChassisSpeeds(
            self.frontLeft.getState(),
            self.frontRight.getState(),
            self.rearLeft.getState(),
            self.rearRight.getState(),
        )

    def driveRobotRelative(self, speeds: ChassisSpeeds) -> None:
        """Drive using robot-relative ChassisSpeeds (called by PathPlanner during paths)."""
        swerveModuleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds)
        fl, fr, rl, rr = SwerveDrive4Kinematics.desaturateWheelSpeeds(
            swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond
        )
        self.frontLeft.setDesiredState(fl)
        self.frontRight.setDesiredState(fr)
        self.rearLeft.setDesiredState(rl)
        self.rearRight.setDesiredState(rr)

    def addVisionMeasurement(self, visionPose: Pose2d, timestamp: float) -> None:
        """Add a Limelight pose measurement to the pose estimator.

        :param visionPose: Field-relative pose from Limelight botpose_wpiblue.
        :param timestamp:  FPGA timestamp (seconds) when the image was captured.
        """
        import numpy as np
        from constants import LimelightConstants
        stdDevs = (
            LimelightConstants.kVisionStdDevX,
            LimelightConstants.kVisionStdDevY,
            LimelightConstants.kVisionStdDevTheta,
        )
        self.odometry.addVisionMeasurement(visionPose, timestamp, stdDevs)

    def setLimelightSubsystem(self, limelight) -> None:
        """Late-bind the Limelight subsystem for vision fusion.

        Called from RobotContainer after both subsystems are constructed.
        Avoids a circular import between DriveSubsystem and LimelightSubsystem.
        """
        self._limelight = limelight

    # ─────────────────────────────────────────────────────────────────────────
