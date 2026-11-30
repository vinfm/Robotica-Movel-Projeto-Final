"""Utilitarios puros de limitacao de taxa (decimacao) e validacao de QoS."""

from typing import Optional, Tuple


class RateGate:
    """Controla a cadencia maxima de execucao com tolerancia a jitter de frames."""

    def __init__(self, rate_hz: float, tolerance_sec: float = 1e-3) -> None:
        self.rate_hz = float(rate_hz)
        self.tolerance_sec = max(0.0, float(tolerance_sec))
        self._last_allowed_sec: Optional[float] = None

    def reset(self) -> None:
        """Limpa o timestamp da ultima liberacao."""
        self._last_allowed_sec = None

    def should_run(self, now_sec: float) -> bool:
        """Retorna True se o intervalo minimo desde a ultima execucao foi atingido."""
        now = float(now_sec)
        if self.rate_hz <= 0.0:
            return True

        if self._last_allowed_sec is None or now < self._last_allowed_sec:
            self._last_allowed_sec = now
            return True

        min_period = max(0.0, (1.0 / self.rate_hz) - self.tolerance_sec)
        if (now - self._last_allowed_sec) >= min_period:
            self._last_allowed_sec = now
            return True

        return False


def normalize_qos_reliability(value: str) -> Tuple[str, bool]:
    """Normaliza o modo de confiabilidade QoS ('reliable' ou 'best_effort')."""
    cleaned = str(value).strip().lower()
    if cleaned in ('reliable', 'best_effort'):
        return (cleaned, True)
    return ('reliable', False)
