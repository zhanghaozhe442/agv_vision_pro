"""检查当前两轴路线，提前说明会被哪条中心安全线拒绝；不修改坐标。"""
import math


def crosses(a, b, bounds):
    low, high = 0., 1.
    for p, q, lo, hi in zip(a, b, bounds[::2], bounds[1::2]):
        lo += .01
        hi -= .01
        delta = q-p
        if abs(delta) < .00001:
            if not lo <= p <= hi:
                return False
        else:
            first, last = sorted(((lo-p)/delta, (hi-p)/delta))
            low, high = max(low, first), min(high, last)
            if low > high:
                return False
    return True


def check_route(config, point_ids=None):
    """按起点0/0和表内顺序检查；只报告，不代替固件每次启动检查。"""
    results = []
    rects = config['rectangles']
    if any(not r['ready'] for r in rects):
        return [dict(point=0, text='中心安全线未全部启用，固件会拒绝开启保护的跑点')]
    outer = rects[0]['bounds']
    tol = config['settings'].get('field_edge_tolerance_mm', 5)
    start = [0., 0.]

    def hit(a, end, order):
        if any(end[i] < outer[2*i]-tol or end[i] > outer[2*i+1]+tol for i in range(2)):
            return '目标在估算外框之外'
        corner = [end[0], a[1]] if order == 0 else [a[0], end[1]]
        for first, last in ((a, corner), (corner, end)):
            for n, rect in enumerate(rects[1:], 1):
                if crosses(first, last, rect['bounds']):
                    return '路径穿过禁区%d' % n
        return ''

    itinerary = []
    for row, p in enumerate(config['points'], 1):
        if point_ids is not None and row not in point_ids:
            continue
        if row in (4, 9):
            index = 0 if row == 4 else 1
            departures = config.get('departures', [])
            if len(departures) == 2 and departures[index]['ready'] & 1:
                itinerary.append((14+index, departures[index]))
        itinerary.append((row, p))
    for row, p in itinerary:
        end = p['target'][:2]
        problem = '目标未启用' if not p['ready'] & 1 else ''
        if not all(math.isfinite(float(v)) for v in p['target']):
            problem = '目标含无效数值'
        if not problem:
            problem = hit(start, end, p['order'])
            if problem and '禁区' in problem and not hit(start, end, 1-p['order']):
                problem += '；可改为' + ('先Y后X' if p['order'] == 0 else '先X后Y')
        if problem:
            results.append(dict(point=row, text='点%d %s：%s' % (row, p['name'], problem)))
        start = end
    return results
