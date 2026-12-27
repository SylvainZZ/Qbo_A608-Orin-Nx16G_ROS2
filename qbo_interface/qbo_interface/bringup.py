"""Read-only interpretation of the existing Bringup diagnostic contract.

No ROS imports, dependencies, service calls, process control or readiness policy.
The manager and its profile details must come from the same received array.
"""

import re


MANAGER = ('qbo_bringup_manager', 'qbo_bringup/manager')
PREFIX = 'qbo_bringup/profile/'
PROFILE_NAME = re.compile(r'[A-Z][A-Z0-9_]*')
PROFILE_LEVELS = {'RUNNING': 0, 'STARTING': 1, 'STOPPING': 1,
                  'ERROR': 2, 'STOPPED': 3}


def _field(entry, key):
    values = [pair['value'] for pair in entry['values'] if pair['key'] == key]
    return values[0] if len(values) == 1 and isinstance(values[0], str) else None


def _names(entry, key, *, inventory=False):
    """Treat explicitly empty lists differently from missing or ambiguous keys."""
    value = _field(entry, key)
    if value is None:
        return None
    if value == 'none' or (inventory and value == ''):
        return []
    names = [name.strip() for name in value.split(',')]
    if len(set(names)) != len(names) or not all(PROFILE_NAME.fullmatch(n) for n in names):
        return None
    return names


def _profile_name(entry):
    name = entry['name']
    if name.startswith(PREFIX):
        profile = name[len(PREFIX):]
        if PROFILE_NAME.fullmatch(profile) and entry['hardware_id'] == profile.lower():
            return profile
    return None


def _profile_state(entry, manager, name, running, errors):
    if entry is None or entry['batch_id'] != manager['batch_id']:
        return 'UNKNOWN', 'Diagnostic individuel absent du dernier lot manager.'
    if entry['duplicate_in_batch'] or entry['expired']:
        return 'UNKNOWN', 'Diagnostic individuel ambigu ou périmé.'
    state = _field(entry, 'state')
    if (state not in PROFILE_LEVELS or entry['level'] != PROFILE_LEVELS[state]
            or (state == 'RUNNING') != (name in running)
            or (state == 'ERROR') != (name in errors)):
        return 'UNKNOWN', 'État individuel incohérent ou indéterminé.'
    # The manager samples process.poll() after get_state(). A process can die
    # between these two operations; do not claim a running launch in that case.
    if state == 'RUNNING' and _field(entry, 'alive') != 'true':
        return 'UNKNOWN', 'Processus launch non confirmé vivant.'
    return state, ''


def bringup_snapshot(entries):
    """Project native diagnostic entries without inventing operational states."""
    view = {'state': 'MISSING', 'native_state': None, 'age_s': None,
            'running_count': None, 'available_count': None, 'profiles': [],
            'reason': 'Aucun diagnostic du manager reçu.'}
    manager = next((e for e in entries if (e['hardware_id'], e['name']) == MANAGER), None)
    if manager is None:
        return view

    view.update(native_state=manager['state'], age_s=manager['age_s'])
    available = _names(manager, 'available_profiles', inventory=True)
    disabled = _names(manager, 'disabled_profiles', inventory=True)
    inventory_valid = (available is not None and disabled is not None
                       and not set(available).intersection(disabled))
    if inventory_valid:
        view['profiles'] = [{'name': n, 'state': 'UNKNOWN', 'reason': ''}
                            for n in available + disabled]
    if manager['expired']:
        view.update(state='STALE', reason='Dernier diagnostic périmé ; inventaire historique.')
        return view

    running = _names(manager, 'active_profiles')
    tracked = _names(manager, 'tracked_profiles')
    errors = _names(manager, 'error_profiles')
    # The global lists describe the manager's bookkeeping, not hardware health.
    lists_valid = (inventory_valid and running is not None and tracked is not None
                   and errors is not None and set(tracked) <= set(available)
                   and set(running) <= set(tracked) and set(errors) <= set(tracked)
                   and not set(running).intersection(errors)
                   and _field(manager, 'active_profiles_count') == str(len(running)))
    if manager['duplicate_in_batch'] or not lists_valid:
        view.update(state='INVALID', reason='Diagnostic manager incomplet, ambigu ou incohérent.')
        return view

    state, level = ('ERROR', 2) if errors else (
        ('IDLE', 0) if not tracked else (
            ('ACTIVE', 0) if set(tracked) == set(running) else ('TRANSITION', 1)))
    if manager['level'] != level:
        view.update(state='INVALID', reason='Niveau natif incohérent avec les listes manager.')
        return view

    individual = {name: entry for entry in entries if (name := _profile_name(entry))}
    if any(entry['batch_id'] == manager['batch_id'] and name not in tracked
           for name, entry in individual.items()):
        view.update(state='INVALID', reason='Diagnostic individuel non suivi dans le même lot.')
        return view

    view.update(state=state, running_count=len(running), available_count=len(available),
                reason=manager['message'])
    for row in view['profiles']:
        name = row['name']
        if name in disabled:
            row['state'] = 'DISABLED'
        elif name not in tracked:
            row['state'] = 'NOT_TRACKED'
        else:
            row['state'], row['reason'] = _profile_state(
                individual.get(name), manager, name, running, errors)
    return view
