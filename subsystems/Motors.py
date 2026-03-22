import rev
import commands2
from constants import DriveConstants, ArmConstants


class Intake(commands2.Subsystem):
    def __init__(self):
        super().__init__()
        self.setName("Intake")

        self.Bed = rev.SparkMax(
            DriveConstants.Bedrollers, rev.SparkLowLevel.MotorType.kBrushless
        )
        self.Rollers = rev.SparkMax(
            DriveConstants.Rollers, rev.SparkLowLevel.MotorType.kBrushless
        )
        self.Arm = rev.SparkMax(
            DriveConstants.Arm, rev.SparkLowLevel.MotorType.kBrushless
        )
        self.Index = rev.SparkMax(
            DriveConstants.Index, rev.SparkLowLevel.MotorType.kBrushless
        )

        self.ArmEncoder = self.Arm.getEncoder()
        # ─── ADDED: Phase 1 — use ArmConstants for soft limits ───────────────
        # kStowedPosition is the upper (stow) soft limit.
        # kDeployedPosition is the lower (deploy) soft limit. TUNE ON ROBOT.
        self.ArmMaxPos = ArmConstants.kStowedPosition
        self.ArmMinPos = ArmConstants.kDeployedPosition
        # ─────────────────────────────────────────────────────────────────────


    def startArm(self, speed: float):
        position = self.ArmEncoder.getPosition()

        if speed > 0 and position >= self.ArmMaxPos:
            self.Arm.set(0)
        elif speed < 0 and position <= self.ArmMinPos:
            self.Arm.set(0)
        else:
            self.Arm.set(speed)

    def startIntake(self, speed: float):
        self.Rollers.set(speed)

    def stopIntake(self):
        self.Rollers.set(0)

    def stopArm(self):
        self.Arm.set(0)

    def startBed(self,speed):
        self.Bed.set(speed)

    def stopBed(self):
        self.Bed.set(0)
    
    def startIndex(self,speed):
        self.Index.set(speed)
    def stopIndex(self):
        self.Index.set(0)

    # ─── ADDED: Phase 1 — position-based arm control ─────────────────────────
    def deployArm(self) -> None:
        """Run arm toward deployed (down) position; stops at soft limit."""
        self.startArm(-ArmConstants.kMoveSpeed)

    def stowArm(self) -> None:
        """Run arm toward stowed (up) position; stops at soft limit."""
        self.startArm(ArmConstants.kMoveSpeed)

    def isArmStowed(self) -> bool:
        """True when arm has reached the stowed position."""
        return self.ArmEncoder.getPosition() >= self.ArmMaxPos - ArmConstants.kPositionTolerance

    def isArmDeployed(self) -> bool:
        """True when arm has reached the deployed position."""
        return self.ArmEncoder.getPosition() <= self.ArmMinPos + ArmConstants.kPositionTolerance

    def resetArmEncoder(self) -> None:
        """Zero the arm encoder at its current position (called on Start button)."""
        self.ArmEncoder.setPosition(0)
        self.ArmMaxPos = ArmConstants.kStowedPosition
        self.ArmMinPos = ArmConstants.kDeployedPosition
    # ─────────────────────────────────────────────────────────────────────────

