"""
Le port serie concret. Il ne comprend rien a ce qu'il transporte.

C'est volontairement le fichier le plus bete du module : ouvrir, ecrire
des octets, lire des octets, fermer. Toute la logique est dans
protocol.py (qui n'a pas de port) et client.py (qui ne sait pas si son
interlocuteur est en silicium). C'est ce decoupage qui permet a
fake.py de se substituer a ce fichier sans que personne ne s'en apercoive.

Interface volontairement identique a celle de FakeRobot : `write`,
`read`, `in_waiting`, `close`, `is_open`. Un client ecrit contre l'un
tourne contre l'autre.
"""

from __future__ import annotations

import time
from collections.abc import Callable

from ..config.schema import RobotConfig

#: Temps laisse a l'Uno pour redemarrer apres l'ouverture du port.
#:
#: L'ouverture d'un port serie fait basculer DTR, ce qui declenche le
#: reset du bootloader. Pendant environ deux secondes, la carte ne
#: repond pas -- et l'oublier fait perdre beaucoup de temps : la
#: poignee de main echoue, on soupconne le protocole, le cablage, le
#: debit, et le probleme etait juste qu'on parlait trop tot.
BOOT_DELAY_S = 2.0


class TransportError(Exception):
    """Le port ne s'ouvre pas, ou disparait en cours de route."""


class SerialTransport:
    """Un port serie, vu comme un tuyau d'octets non bloquant.

    `read()` rend ce qui est disponible et rien de plus : c'est le
    client qui decide combien de temps il accepte d'attendre, pas le
    transport. Un `read` bloquant ici rendrait le controle de flux
    impossible a raisonner.
    """

    def __init__(
        self,
        port: str,
        baudrate: int,
        timeout_s: float = 1.0,
        boot_delay_s: float = BOOT_DELAY_S,
        serial_factory: Callable[..., object] | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if serial_factory is None:
            try:
                import serial  # import tardif : pas de port, pas de pyserial
            except ImportError as exc:  # pragma: no cover
                raise TransportError(
                    "pyserial n'est pas installe -- `pip install pyserial`, "
                    "ou travaille contre delta.robot.FakeRobot"
                ) from exc
            serial_factory = serial.Serial

        self.port = port
        self.baudrate = baudrate
        try:
            self._ser = serial_factory(port, baudrate, timeout=timeout_s)
        except Exception as exc:
            raise TransportError(
                f"impossible d'ouvrir {port} a {baudrate} bauds : {exc}. "
                "Port deja pris par un moniteur serie ?"
            ) from exc

        if boot_delay_s > 0:
            sleep(boot_delay_s)
        self.reset_input_buffer()
        self.reset_output_buffer()

    @classmethod
    def from_config(cls, cfg: RobotConfig, port: str | None = None, **kwargs) -> SerialTransport:
        """Le port decrit par la config, sauf si on en impose un autre."""
        return cls(
            port=port or cfg.io.port,
            baudrate=cfg.io.baudrate,
            timeout_s=cfg.io.timeout_s,
            **kwargs,
        )

    def write(self, data: bytes) -> int:
        try:
            n = self._ser.write(data)
        except Exception as exc:
            raise TransportError(f"ecriture impossible sur {self.port} : {exc}") from exc
        return n if n is not None else len(data)

    def read(self, size: int = -1) -> bytes:
        """Rend les octets disponibles, sans jamais bloquer."""
        try:
            available = self._ser.in_waiting
            n = available if size < 0 else min(size, available)
            return self._ser.read(n) if n else b""
        except Exception as exc:
            raise TransportError(f"lecture impossible sur {self.port} : {exc}") from exc

    @property
    def in_waiting(self) -> int:
        return int(self._ser.in_waiting)

    @property
    def is_open(self) -> bool:
        return bool(getattr(self._ser, "is_open", False))

    def reset_input_buffer(self) -> None:
        self._ser.reset_input_buffer()

    def reset_output_buffer(self) -> None:
        self._ser.reset_output_buffer()

    def close(self) -> None:
        self._ser.close()

    def __enter__(self) -> SerialTransport:
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()
