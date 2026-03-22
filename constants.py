#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

"""
The constants module is a convenience place for teams to hold robot-wide
numerical or boolean constants. Don't use this for any other purpose!
"""


import math

from wpimath import units
from wpimath.geometry import Translation2d
from wpimath.kinematics import SwerveDrive4Kinematics

from rev import SparkMax, SparkBaseConfig


class NeoMotorConstants:
    kFreeSpeedRpm = 5676


class DriveConstants:
    # Driving Parameters - Note that these are not the maximum capable speeds of
    # the robot, rather the allowed maximum speeds
    kMaxSpeedMetersPerSecond = 4.8
    kMaxAngularSpeed = math.tau  # radians per second

    kDirectionSlewRate = 1.2  # radians per second
    kMagnitudeSlewRate = 1.8  # percent per second (1 = 100%)
    kRotationalSlewRate = 2.0  # percent per second (1 = 100%)

    # Chassis configuration
    kTrackWidth = units.inchesToMeters(26.5)
    # Distance between centers of right and left wheels on robot
    kWheelBase = units.inchesToMeters(26.5)

    # Distance between front and back wheels on robot
    kModulePositions = [
        Translation2d(kWheelBase / 2, kTrackWidth / 2),
        Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        Translation2d(-kWheelBase / 2, -kTrackWidth / 2),
    ]
    kDriveKinematics = SwerveDrive4Kinematics(*kModulePositions)

    # Angular offsets of the modules relative to the chassis in radians
    kFrontLeftChassisAngularOffset = -math.pi / 2
    kFrontRightChassisAngularOffset = 0
    kBackLeftChassisAngularOffset = math.pi
    kBackRightChassisAngularOffset = math.pi / 2

    # SPARK MAX CAN IDs
    kFrontLeftDrivingCanId = 1
    kRearLeftDrivingCanId = 5
    kFrontRightDrivingCanId = 3
    kRearRightDrivingCanId = 7

    kFrontLeftTurningCanId = 2
    kRearLeftTurningCanId = 6
    kFrontRightTurningCanId = 4
    kRearRightTurningCanId = 8
    Index=9
    Shoot1=10
    Shoot2=11
    Turretturn=12
    Arm = 13
    Bedrollers=14
    Rollers=15




    kGyroReversed = True


class ModuleConstants:
    # The MAXSwerve module can be configured with one of three pinion gears: 12T, 13T, or 14T.
    # This changes the drive speed of the module (a pinion gear with more teeth will result in a
    # robot that drives faster).
    kDrivingMotorPinionTeeth = 14

    # Invert the turning encoder, since the output shaft rotates in the opposite direction of
    # the steering motor in the MAXSwerve Module.
    kTurningEncoderInverted = True

    # Calculations required for driving motor conversion factors and feed forward
    kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60
    kWheelDiameterMeters = 0.0762
    kWheelCircumferenceMeters = kWheelDiameterMeters * math.pi
    # 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15 teeth on the bevel pinion
    kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15)
    kDriveWheelFreeSpeedRps = (
        kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters
    ) / kDrivingMotorReduction

    kDrivingEncoderPositionFactor = (
        kWheelDiameterMeters * math.pi
    ) / kDrivingMotorReduction  # meters
    kDrivingEncoderVelocityFactor = (
        (kWheelDiameterMeters * math.pi) / kDrivingMotorReduction
    ) / 60.0  # meters per second

    kTurningEncoderPositionFactor = math.tau  # radian
    kTurningEncoderVelocityFactor = math.tau / 60.0  # radians per second

    kTurningEncoderPositionPIDMinInput = 0  # radian
    kTurningEncoderPositionPIDMaxInput = kTurningEncoderPositionFactor  # radian

    kDrivingP = 0.04
    kDrivingI = 0
    kDrivingD = 0
    kDrivingFF = 1 / kDriveWheelFreeSpeedRps
    kDrivingMinOutput = -1
    kDrivingMaxOutput = 1

    kTurningP = 1
    kTurningI = 0
    kTurningD = 0
    kTurningFF = 0
    kTurningMinOutput = -1
    kTurningMaxOutput = 1

    kDrivingMotorIdleMode = SparkBaseConfig.IdleMode.kBrake
    kTurningMotorIdleMode = SparkBaseConfig.IdleMode.kBrake

    kDrivingMotorCurrentLimit = 50  # amp
    kTurningMotorCurrentLimit = 20  # amp


class OIConstants:
    kDriverControllerPort = 0
    kDriveDeadband = 0.05


class AutoConstants:
    kMaxSpeedMetersPerSecond = 3
    kMaxAccelerationMetersPerSecondSquared = 3
    kMaxAngularSpeedRadiansPerSecond = math.pi
    kMaxAngularSpeedRadiansPerSecondSquared = math.pi


# ─── ADDED: Phase 1 — Mechanism constants ─────────────────────────────────────

class ArmConstants:
    # Gear ratio: 18-tooth motor pulley -> 60-tooth arm pulley
    kGearRatio = 60.0 / 18.0
    # Encoder positions use the NEO built-in hall-effect encoder (motor rotations).
    # Robot powers on with arm fully stowed; encoder reads ~0.
    # Deploying moves in the negative direction.
    # *** Tune kDeployedPosition on the robot before competition. ***
    kStowedPosition = -0.2      # upper soft limit (slightly above 0 for tolerance)
    kDeployedPosition = -30.0   # lower soft limit — fully deployed; TUNE ON ROBOT
    kPositionTolerance = 0.5    # rotations — "close enough" to consider at position
    kMoveSpeed = 0.3            # fractional motor output for arm movement

class TurretConstants:
    # Gear ratio: 20-tooth motor gear -> 200-tooth turret ring gear = 10:1
    # Encoder is the NEO built-in hall-effect encoder on the motor shaft.
    # Robot powers on with turret centered (straight ahead); encoder reads ~0.
    # +90 deg turret = +2.5 motor rotations; -90 deg turret = -2.5 motor rotations.
    # *** Tune kMaxPosition / kMinPosition on the robot before competition. ***
    kCenterPosition = 0.0
    kMaxPosition = 2.5          # +90 degrees; TUNE ON ROBOT
    kMinPosition = -2.5         # -90 degrees; TUNE ON ROBOT
    kPositionTolerance = 0.05   # rotations
    kAimKp = 0.02               # proportional gain for Limelight auto-aim (Phase 2)

class ShooterConstants:
    kSpinUpTime = 1.0           # seconds to spin up before indexer starts

class OIExtendedConstants:
    kDpadRotationSpeed = 0.4    # fractional output for D-pad rotation

# ──────────────────────────────────────────────────────────────────────────────


# ─── ADDED: Phase 2 — Limelight and PathPlanner constants ─────────────────────

class LimelightConstants:
    kCameraName = "limelight"       # must match table name in Limelight web UI

    # Camera geometry — tune these on the robot
    kCameraHeightMeters = 0.5       # height of camera lens above floor (meters)
    kCameraPitchRadians = 0.0       # camera tilt upward from horizontal (radians)
    kTargetHeightMeters = 2.49      # height of hub target center above floor (meters)

    # Pose estimator trust weights for Limelight measurements.
    # Higher value = less trust. Set kVisionStdDevTheta high to ignore vision heading.
    kVisionStdDevX = 0.5            # meters
    kVisionStdDevY = 0.5            # meters
    kVisionStdDevTheta = 999.0      # radians

    # Pipeline indices configured in Limelight web UI
    kAprilTagPipeline = 0
    kBallDetectorPipeline = 1

    # Distance (meters) -> required shooter RPM lookup table.
    # Code interpolates linearly between entries. TUNE ON ROBOT.
    kShooterRPMTable = {
        2.0: 2800,
        3.0: 3300,
        4.0: 3800,
        5.0: 4300,
        6.0: 4800,
    }


class PathPlannerConstants:
    # PID gains for PathPlanner holonomic path controller. TUNE ON ROBOT.
    kTranslationP = 5.0
    kTranslationI = 0.0
    kTranslationD = 0.0
    kRotationP = 5.0
    kRotationI = 0.0
    kRotationD = 0.0

    # Default autonomous timing (seconds).
    # These seed SmartDashboard entries; adjust from dashboard without redeploying.
    kAutoShootTimeDefault = 3.0
    kAutoCollectTimeDefault = 4.0

# ──────────────────────────────────────────────────────────────────────────────
