import rev
import commands2
from constants import DriveConstants, TurretConstants


class Turn(commands2.Subsystem):
    def __init__(self):
        super().__init__()
        self.setName("Turn")

        self.Turret = rev.SparkMax(
            DriveConstants.Turretturn, rev.SparkLowLevel.MotorType.kBrushless
        )

        self.TurretEncoder = self.Turret.getEncoder()

        # ─── ADDED: Phase 1 — use TurretConstants for soft limits ────────────
        # Encoder starts at 0 when robot powers on with turret centered.
        # Positive = right, negative = left (tune sign on robot).
        self.TurretMaxPos = TurretConstants.kMaxPosition
        self.TurretMinPos = TurretConstants.kMinPosition
        # ─────────────────────────────────────────────────────────────────────

    # ─── ADDED: Phase 1 — renamed from 'Turret' to avoid shadowing self.Turret ──
    def moveTurret(self, speed: float) -> None:
        """Move the turret at the given speed with soft limits."""
        position = self.TurretEncoder.getPosition()

        if speed > 0 and position >= self.TurretMaxPos:
            self.Turret.set(0)
        elif speed < 0 and position <= self.TurretMinPos:
            self.Turret.set(0)
        else:
            self.Turret.set(speed)

    def stopTurret(self) -> None:
        self.Turret.set(0)

    def getPosition(self) -> float:
        """Returns current turret motor shaft position in rotations."""
        return self.TurretEncoder.getPosition()

    def resetEncoder(self) -> None:
        """Zero the encoder at the current position (called on Start button)."""
        self.TurretEncoder.setPosition(0)
    # ─────────────────────────────────────────────────────────────────────────
