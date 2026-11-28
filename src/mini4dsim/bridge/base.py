"""Abstract interface for simulator communication bridges."""

from abc import ABC, abstractmethod


class SimBridge(ABC):
    """Abstract base class for lockstep or topic-based simulator bridges."""

    @abstractmethod
    def serve_forever(self) -> None:
        """Start serving simulator communication until stopped."""

    @abstractmethod
    def stop(self) -> None:
        """Signal the bridge to stop serving cleanly."""
