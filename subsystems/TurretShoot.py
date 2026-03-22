import rev
import commands2
from constants import DriveConstants

class Shooter(commands2.Subsystem):
    def __init__(self):
        super().__init__()
        self.setName("Shooter")

        self.Shoot1 = rev.SparkMax(
            DriveConstants.Shoot1, rev.SparkLowLevel.MotorType.kBrushless
        )
        self.Shoot2 = rev.SparkMax(
            DriveConstants.Shoot2, rev.SparkLowLevel.MotorType.kBrushless
        )

        # ─── ADDED: Phase 1 — Shoot2 runs inverted so both wheels spin inward ─
        # The two shooter motors face each other; they must counter-rotate.
        # If balls shoot backwards, swap which motor is inverted.
        config2 = rev.SparkBaseConfig()
        config2.inverted(True)
        self.Shoot2.configure(
            config2,
            rev.SparkMax.ResetMode.kNoResetSafeParameters,
            rev.SparkMax.PersistMode.kNoPersistParameters,
        )
        # ─────────────────────────────────────────────────────────────────────

    def startShoot(self, speed: float) -> None:
        self.Shoot1.set(speed)
        self.Shoot2.set(speed)  # Shoot2 is hardware-inverted, so this runs opposite

    def stopShoot(self) -> None:
        self.Shoot1.set(0)
        self.Shoot2.set(0)