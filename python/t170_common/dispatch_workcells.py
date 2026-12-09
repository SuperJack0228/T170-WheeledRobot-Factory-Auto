"""Read-only workcell identification from dispatch-assigned station names."""


def assigned_workcell(status, catalog):
    result = dict(group=None, state='inactive', points={}, message='未进入调度')
    if not status.get('active'):
        return result
    points = status.get('assignment_points') or {}
    # Same port-one / port-two fallback as tasks/assignment.cpp.
    stations = dict(
        tray_station=points.get('raw_material_point', ''),
        belt_station=points.get('sequence_one_port_one') or points.get('sequence_one_port_two', ''),
        out_station=points.get('sequence_two_port_one') or points.get('sequence_two_port_two', ''),
        tray2_station=points.get('well_done_point', ''))
    stations = {key: value.strip() for key, value in stations.items()
                if isinstance(value, str) and value.strip()}
    result['points'] = stations
    if not stations:
        return dict(result, state='unassigned', message='等待调度分配工作站点')
    candidates = [row['group'] for row in catalog['groups']
                  if all(row[key] == value for key, value in stations.items())]
    if len(candidates) == 1:
        return dict(result, group=candidates[0], state='matched', message='按调度下发的工作站点匹配')
    known = {row['group'] for row in catalog['groups']
             if any(row[key] == value for key, value in stations.items())}
    if len(known) > 1 or len(candidates) > 1:
        return dict(result, state='conflict', message='调度点位跨组或站点配置重复，请核对')
    return dict(result, state='unknown', message='调度点位未完整匹配机床组配置')
