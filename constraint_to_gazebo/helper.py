from lxml import etree


def getOrigin(constraint: etree.Element, tag: str) -> tuple[str | None, str | None]:
    """Return (xyz, rpy) strings for an optional origin element."""
    elem = constraint.find(tag)
    if elem is None:
        return None, None
    return elem.get('xyz'), elem.get('rpy')


def getAxis(constraint: etree.Element, tag: str) -> str:
    """Return the xyz axis string for an optional axis element, defaulting to '1 0 0' like urdfdom."""
    elem = constraint.find(tag)
    if elem is None or elem.get('xyz') is None:
        return "1 0 0"
    return elem.get('xyz')
