"""Deterministic worker adapter for existing command/protocol fixtures.

Concurrency regressions use the real PlanningWorker instead. This adapter lets
existing numerical assertions select exactly when a proposal completes.
"""

class InlinePlanningWorker:
    def __init__(self, compute, wake):
        self.compute = compute
        self.completed = []

    def submit(self, request):
        self.completed.append(self.compute(request))

    def take(self):
        completed, self.completed = self.completed, []
        return completed

    def observe(self, observation):
        self.compute.observe(observation)

    def take_observation_error(self):
        return None

    def cancel_pending(self):
        pass

    def close(self):
        pass


class DeferredPlanningWorker(InlinePlanningWorker):
    """Capture a request and complete it only when a fixture advances planning."""
    def __init__(self, compute, wake):
        super().__init__(compute, wake)
        self.pending = None

    def submit(self, request):
        self.pending = request

    def cancel_pending(self):
        self.pending = None

    def complete(self):
        request, self.pending = self.pending, None
        completion = self.compute(request)
        self.completed.append(completion)
        return completion
