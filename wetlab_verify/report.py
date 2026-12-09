from __future__ import annotations


class Stage:
    def __init__(self, key, title):
        self.key, self.title, self.checks = key, title, []

    def add(self, cid, name, passed, measured=None, threshold=None, unit="", detail="", items=None):
        self.checks.append(dict(id=cid, name=name, passed=bool(passed), measured=measured, threshold=threshold,
                                unit=unit, detail=detail, items=items or []))
        return bool(passed)

    @property
    def passed(self):
        return bool(self.checks) and all(c["passed"] for c in self.checks)

    def to_dict(self):
        n = len(self.checks)
        return dict(title=self.title, passed=self.passed, n_checks=n, n_passed=sum(c["passed"] for c in self.checks),
                    checks=self.checks)


def r(x, n=3):
    return None if x is None else round(float(x), n)
