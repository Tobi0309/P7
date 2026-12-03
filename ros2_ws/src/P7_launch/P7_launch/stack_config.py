"""Loads config/basic.yaml + config/advanced.yaml, the stack's tuning parameters.

Both files have one section per node (plus flight_height). Each parameter is set in exactly one
of the two files; a key in both raises an error. Nested dicts are flattened with '/' (ego-planner's
parameter names, e.g. grid_map/resolution). Values derived from flight_height are added here so
they are set in one place only.

    config = load_stack_config()
    Node(..., parameters=[config.params('dsp')])
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory

SECTIONS = ('flight_height', 'floor_height_map', 'frontier_segmentation', 'frontier_viewpoint_optimization',
            'frontier_viewpoint_selection', 'dsp', 'ego_planner', 'traj_server', 'human_detection')

# Parameters filled in from flight_height and from other nodes' sections; setting them in a file is
# an error.
_DERIVED = {
    'dsp': ('optimal_voxel_height', 'floor_height_topic', 'min_height_above_ground', 'max_height_above_ground'),
    'frontier_viewpoint_optimization': ('floor_height_topic', 'min_height_above_ground', 'max_height_above_ground',
                                        'preferred_height_above_ground', 'altitude_reference_z',
                                        'max_volume_height_above_ground', 'obstacle_clearance'),
    'frontier_segmentation': ('floor_height_topic', 'max_frontier_height_above_ground'),
    'ego_planner': ('grid_map/map_size_z',),
}


def _flatten(section, prefix=''):
    flat = {}
    for key, value in (section or {}).items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(_flatten(value, name + '/'))
        else:
            flat[name] = value
    return flat


def _read(path):
    with open(path) as stream:
        data = yaml.safe_load(stream) or {}
    unknown = set(data) - set(SECTIONS)
    if unknown:
        raise ValueError(f'{path}: unknown section(s) {sorted(unknown)}; expected {list(SECTIONS)}.')
    return {name: _flatten(data.get(name)) for name in SECTIONS}


class StackConfig:
    def __init__(self, basic_path=None, advanced_path=None):
        config_dir = os.path.join(get_package_share_directory('P7_launch'), 'config')
        basic_path = basic_path or os.path.join(config_dir, 'basic.yaml')
        advanced_path = advanced_path or os.path.join(config_dir, 'advanced.yaml')
        basic, advanced = _read(basic_path), _read(advanced_path)

        self._sections = {}
        for name in SECTIONS:
            both = set(basic[name]) & set(advanced[name])
            if both:
                raise ValueError(f'{name}: {sorted(both)} set in both basic.yaml and advanced.yaml; '
                                 'keep each parameter in one file.')
            merged = {**advanced[name], **basic[name]}
            derived = set(merged) & set(_DERIVED.get(name, ()))
            if derived:
                raise ValueError(f'{name}: {sorted(derived)} are derived by the launch; remove them.')
            self._sections[name] = merged

        self.flight = self._flight_height(self._sections['flight_height'])

    @staticmethod
    def _flight_height(settings):
        try:
            average = float(settings['average_height'])
            minimum = float(settings['min_height'])
            maximum = float(settings['max_height'])
            frontier = float(settings['max_frontier_height'])
            resolution = float(settings['map_resolution'])
            ego_map_height = float(settings['ego_map_height'])
        except KeyError as missing:
            raise ValueError(f'flight_height: {missing} is missing.') from None
        if not minimum < average < maximum:
            raise ValueError(f'flight_height: need min_height < average_height < max_height '
                             f'(got {minimum}, {average}, {maximum}).')
        if frontier <= 0.0 or resolution <= 0.0 or ego_map_height < 1.0:
            raise ValueError('flight_height: need max_frontier_height > 0, map_resolution > 0, '
                             'ego_map_height >= 1.')
        return {
            'average_height': average,
            'min_height': minimum,
            'max_height': maximum,
            'max_frontier_height': frontier,
            'map_resolution': resolution,
            'ego_map_height': ego_map_height,
            # DSP takes its preferred height above the floor in voxels.
            'dsp_optimal_voxel_height': max(1, round(average / resolution)),
        }

    def params(self, section):
        """ROS parameters for one node: the file values plus the derived ones."""
        params = dict(self._sections[section])
        h = self.flight
        floor_topic = self._sections['floor_height_map'].get('output_topic', '/floor_height_map')
        if section == 'dsp':
            params.update(optimal_voxel_height=h['dsp_optimal_voxel_height'], floor_height_topic=floor_topic,
                          min_height_above_ground=h['min_height'], max_height_above_ground=h['max_height'])
        elif section == 'frontier_viewpoint_optimization':
            params.update(floor_height_topic=floor_topic, min_height_above_ground=h['min_height'],
                          max_height_above_ground=h['max_height'],
                          preferred_height_above_ground=h['average_height'],
                          altitude_reference_z=h['average_height'],
                          max_volume_height_above_ground=h['max_frontier_height'],
                          # Viewpoints DSP could never route to are not proposed.
                          obstacle_clearance=float(self._sections['dsp'].get('obstacle_padding', 0.5)))
        elif section == 'frontier_segmentation':
            params.update(floor_height_topic=floor_topic, max_frontier_height_above_ground=h['max_frontier_height'])
        elif section == 'ego_planner':
            # Convenience keys: one value for every place ego-planner needs it.
            for key, targets in (('max_vel', ('manager/max_vel', 'optimization/max_vel', 'bspline/limit_vel')),
                                 ('max_acc', ('manager/max_acc', 'optimization/max_acc', 'bspline/limit_acc')),
                                 ('planning_horizon', ('fsm/planning_horizon', 'manager/planning_horizon'))):
                if key in params:
                    value = params.pop(key)
                    params.update({target: value for target in targets})
            params['grid_map/map_size_z'] = h['ego_map_height']
        return params

    def goal_converter_params(self):
        """goal_converter_dsp: manual /goal clicks at the preferred height."""
        return {'goal_height': self.flight['average_height']}


def load_stack_config(basic_path=None, advanced_path=None):
    return StackConfig(basic_path, advanced_path)
