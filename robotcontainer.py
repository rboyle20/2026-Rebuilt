import math

import commands2
import commands2.button
import wpimath
import wpilib
from wpilib import SmartDashboard

from commands2 import InstantCommand, cmd

from constants import (
    DriveConstants,
    OIConstants,
    # ─── ADDED: Phase 1 ───────────────────────────────────────────────────────
    ArmConstants,
    TurretConstants,
    ShooterConstants,
    OIExtendedConstants,
    # ─────────────────────────────────────────────────────────────────────────
    # ─── ADDED: Phase 2 ───────────────────────────────────────────────────────
    LimelightConstants,
    PathPlannerConstants,
    # ─────────────────────────────────────────────────────────────────────────
)
from subsystems.drivesubsystem import DriveSubsystem
from subsystems.Motors import Intake
from subsystems.TurretTurn import Turn
from subsystems.TurretShoot import Shooter
# ─── ADDED: Phase 2 ───────────────────────────────────────────────────────────
from subsystems.limelight import LimelightSubsystem
from commands.llcollect import LLCollect
from pathplannerlib.auto import AutoBuilder, NamedCommands
# ──────────────────────────────────────────────────────────────────────────────


class RobotContainer:
    def __init__(self) -> None:
        # Subsystems
        self.robotDrive = DriveSubsystem()
        self.Motors = Intake()
        self.Shooter = Shooter()
        self.Aiming = Turn()

        self.driverController = commands2.button.CommandXboxController(
            OIConstants.kDriverControllerPort
        )

        # ─── ADDED: Phase 1 — drive mode state ───────────────────────────────
        self.fieldOriented = False   # toggled by left stick click
        self.diamondMode = False     # toggled by X button
        # ─────────────────────────────────────────────────────────────────────

        # ─── ADDED: Phase 2 — Limelight and PathPlanner setup ────────────────
        self.limelight = LimelightSubsystem()
        self.robotDrive.setLimelightSubsystem(self.limelight)

        # Seed adjustable auto timer values on SmartDashboard.
        # Edit these from the driver station dashboard during the match (no redeploy needed).
        SmartDashboard.putNumber("Auto/ShootTime", PathPlannerConstants.kAutoShootTimeDefault)
        SmartDashboard.putNumber("Auto/CollectTime", PathPlannerConstants.kAutoCollectTimeDefault)

        # Register named commands for use in PathPlanner GUI .auto files.
        # Names here must exactly match what is typed in the PathPlanner GUI.
        NamedCommands.registerCommand(
            "StartIntake",
            InstantCommand(lambda: self.Motors.startIntake(0.7), self.Motors),
        )
        NamedCommands.registerCommand(
            "StopIntake",
            InstantCommand(lambda: self.Motors.stopIntake(), self.Motors),
        )
        NamedCommands.registerCommand(
            "StartShooter",
            InstantCommand(lambda: self.Shooter.startShoot(1.0), self.Shooter),
        )
        NamedCommands.registerCommand(
            "StopShooter",
            InstantCommand(
                lambda: (self.Shooter.stopShoot(), self.Motors.stopIndex())
            ),
        )
        NamedCommands.registerCommand(
            "Shoot",
            self._buildShooterCommand(),
        )
        NamedCommands.registerCommand(
            "StartBed",
            InstantCommand(lambda: self.Motors.startBed(0.5), self.Motors),
        )
        NamedCommands.registerCommand(
            "StopBed",
            InstantCommand(lambda: self.Motors.stopBed(), self.Motors),
        )
        NamedCommands.registerCommand(
            "LLCollect",
            LLCollect(self.limelight, self.robotDrive, self.Motors),
        )

        # Auto mode chooser — populated from deploy/pathplanner/autos/*.auto files.
        self.autoChooser = AutoBuilder.buildAutoChooser("")
        SmartDashboard.putData("Auto Mode", self.autoChooser)
        # ─────────────────────────────────────────────────────────────────────

        self.configureButtonBindings()

        # ─── ADDED: Phase 1 — updated default drive command ──────────────────
        # Left stick XY = translation, D-pad left/right = rotation.
        # State flags fieldOriented and diamondMode are read each loop.
        self.robotDrive.setDefaultCommand(
            commands2.RunCommand(
                lambda: self.robotDrive.drive(
                    -wpimath.applyDeadband(
                        self.driverController.getLeftY(), OIConstants.kDriveDeadband
                    ),
                    -wpimath.applyDeadband(
                        self.driverController.getLeftX(), OIConstants.kDriveDeadband
                    ),
                    self._getDpadRotation(),
                    self.fieldOriented,
                    True,
                    self.diamondMode,
                ),
                self.robotDrive,
            )
        )
        # ─────────────────────────────────────────────────────────────────────

    # ─── ADDED: Phase 1 — D-pad rotation helper ──────────────────────────────
    def _getDpadRotation(self) -> float:
        """Returns rotation output for D-pad left/right; 0 if not pressed."""
        pov = self.driverController.getPOV()
        if pov == 90:    # D-pad right → turn right (negative in WPILib convention)
            return -OIExtendedConstants.kDpadRotationSpeed
        elif pov == 270:  # D-pad left → turn left
            return OIExtendedConstants.kDpadRotationSpeed
        return 0.0
    # ─────────────────────────────────────────────────────────────────────────

    def configureButtonBindings(self) -> None:
        # ─── ADDED: Phase 1 — full control scheme ────────────────────────────

        # Left stick click: toggle field-oriented drive
        self.driverController.leftStick().onTrue(
            InstantCommand(
                lambda: setattr(self, "fieldOriented", not self.fieldOriented)
            )
        )

        # X button: toggle diamond drive mode (FR corner leads)
        self.driverController.x().onTrue(
            InstantCommand(
                lambda: setattr(self, "diamondMode", not self.diamondMode)
            )
        )

        # Left trigger: deploy arm + spin intake roller while held;
        # on release, stow arm and stop roller.
        self.driverController.leftTrigger().whileTrue(
            cmd.runEnd(
                lambda: (
                    self.Motors.deployArm(),
                    self.Motors.startIntake(0.7),
                ),
                lambda: self.Motors.stopIntake(),
                self.Motors,
            )
        )
        # When trigger releases, run a command that stows arm until it's home.
        self.driverController.leftTrigger().onFalse(
            cmd.runEnd(
                lambda: self.Motors.stowArm(),
                lambda: self.Motors.stopArm(),
                self.Motors,
            ).until(lambda: self.Motors.isArmStowed())
        )

        # B button: toggle bed rollers on/off.
        # (Hold for reverse is not bound here; add a second button if needed.)
        self.driverController.b().toggleOnTrue(
            cmd.startEnd(
                lambda: self.Motors.startBed(0.5),
                lambda: self.Motors.stopBed(),
                self.Motors,
            )
        )

        # Right trigger: spin up shooter for kSpinUpTime, then add indexer.
        # All stop when trigger is released.
        self.driverController.rightTrigger().whileTrue(
            self._buildShooterCommand()
        )

        # Right bumper: Limelight auto-aim turret toward hub when target visible;
        # falls back to slow manual right if no target.
        # ─── ADDED: Phase 2 — Limelight turret aim ───────────────────────────
        self.driverController.rightBumper().whileTrue(
            cmd.runEnd(
                lambda: self.Aiming.moveTurret(
                    self.limelight.getTurretAdjustment() * TurretConstants.kAimKp
                    if self.limelight.hasTarget()
                    else 0.05
                ),
                lambda: self.Aiming.stopTurret(),
                self.Aiming,
            )
        )
        # ─────────────────────────────────────────────────────────────────────

        # Left bumper: manual turret left
        self.driverController.leftBumper().whileTrue(
            cmd.runEnd(
                lambda: self.Aiming.moveTurret(-0.05),
                lambda: self.Aiming.stopTurret(),
                self.Aiming,
            )
        )

        # Start button: zero arm and turret encoders at current position.
        # Use this when robot is powered on already in the starting config.
        self.driverController.start().onTrue(
            InstantCommand(
                lambda: (
                    self.Motors.resetArmEncoder(),
                    self.Aiming.resetEncoder(),
                )
            )
        )
        # ─────────────────────────────────────────────────────────────────────

    # ─── ADDED: Phase 1 — timed shooter command ──────────────────────────────
    # ─── UPDATED: Phase 2 — shooter speed scales with Limelight distance ─────
    def _buildShooterCommand(self) -> commands2.Command:
        """Spin up shooter for kSpinUpTime (at distance-adjusted speed), then
        run the indexer until the command ends.

        Shooter speed is set by Limelight distance lookup when a target is visible;
        falls back to full speed (1.0) when no target is detected.
        """
        # Neo v1 free-speed RPM used to convert RPM -> fractional output
        _NEO_FREE_RPM = 5676.0

        def _shooterSpeed() -> float:
            if hasattr(self, "limelight") and self.limelight.hasTarget():
                rpm = self.limelight.getShooterRPM()
                return min(rpm / _NEO_FREE_RPM, 1.0)
            return 1.0  # no target → full power

        return (
            cmd.runEnd(
                lambda: self.Shooter.startShoot(_shooterSpeed()),
                lambda: None,
                self.Shooter,
            )
            .withTimeout(ShooterConstants.kSpinUpTime)
            .andThen(
                cmd.runEnd(
                    lambda: (
                        self.Shooter.startShoot(_shooterSpeed()),
                        self.Motors.startIndex(0.5),
                    ),
                    lambda: (
                        self.Shooter.stopShoot(),
                        self.Motors.stopIndex(),
                    ),
                    self.Shooter,
                    self.Motors,
                )
            )
        )
    # ─────────────────────────────────────────────────────────────────────────

    def getAutonomousCommand(self):
        # ─── ADDED: Phase 2 — returns selected PathPlanner auto ──────────────
        return self.autoChooser.getSelected()
        # ─────────────────────────────────────────────────────────────────────
