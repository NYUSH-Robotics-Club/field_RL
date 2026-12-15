"""Synchronous behavior trees. The caller supplies the blackboard and clock."""
from enum import Enum, auto


class Status(Enum):
    SUCCESS = auto()
    FAILURE = auto()
    RUNNING = auto()


class Node:
    def __init__(self, name):
        self.name = self.active_node = self.active_branch = name

    def tick(self, board, now_s=0.):
        raise NotImplementedError

    def halt(self):
        """Discard running work on preemption. Cooldown deadlines survive."""


class Condition(Node):
    def __init__(self, name, predicate):
        super().__init__(name)
        self.predicate = predicate

    def tick(self, board, now_s=0.):
        return Status.SUCCESS if self.predicate(board) else Status.FAILURE


class Action(Node):
    def __init__(self, name, run, on_halt=None):
        super().__init__(name)
        self.run = run
        self.on_halt = on_halt
        self.running = False

    def tick(self, board, now_s=0.):
        result = self.run(board)
        if not isinstance(result, Status):
            raise TypeError(f'{self.name} must return a Status')
        self.running = result is Status.RUNNING
        return result

    def halt(self):
        if self.running and self.on_halt:
            self.on_halt()
        self.running = False


class _Composite(Node):
    reactive = False

    def __init__(self, name, *children):
        super().__init__(name)
        self.children = children
        self.running = None

    def halt(self):
        if self.running is not None:
            self.children[self.running].halt()
            self.running = None

    def tick(self, board, now_s=0.):
        # Memory nodes resume at the running child. Reactive nodes recheck
        # higher priorities and halt displaced subtrees, including their cursors.
        start = 0 if self.reactive or self.running is None else self.running
        for i in range(start, len(self.children)):
            child = self.children[i]
            result = child.tick(board, now_s)
            self.active_branch, self.active_node = child.name, child.active_node
            if i == self.running:
                self.running = None
            if result is self.advance_on:
                continue
            self.halt()
            if result is Status.RUNNING:
                self.running = i
            return result
        return self.advance_on


class Sequence(_Composite):
    advance_on = Status.SUCCESS


class Fallback(_Composite):
    advance_on = Status.FAILURE


class ReactiveSequence(Sequence):
    reactive = True


class ReactiveFallback(Fallback):
    reactive = True


class _Decorator(Node):
    def __init__(self, name, child):
        super().__init__(name)
        self.child = child

    def halt(self):
        self.child.halt()

    def tick(self, board, now_s=0.):
        result = self.child.tick(board, now_s)
        self.active_branch, self.active_node = self.child.name, self.child.active_node
        return result


class Inverter(_Decorator):
    def tick(self, board, now_s=0.):
        result = super().tick(board, now_s)
        if result is Status.RUNNING:
            return result
        return Status.FAILURE if result is Status.SUCCESS else Status.SUCCESS


class Cooldown(_Decorator):
    """Fail until the given number of simulation seconds after a success."""

    def __init__(self, name, child, seconds):
        super().__init__(name, child)
        if seconds < 0:
            raise ValueError('Cooldown must be non-negative')
        self.seconds = seconds
        self.ready_at = float('-inf')

    def tick(self, board, now_s=0.):
        if now_s < self.ready_at:
            self.active_node = self.active_branch = self.name
            return Status.FAILURE
        result = super().tick(board, now_s)
        if result is Status.SUCCESS:
            self.ready_at = now_s + self.seconds
        return result
