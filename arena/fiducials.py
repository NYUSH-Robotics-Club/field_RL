"""Visual-only MJCF decals shared by the simulator and RGB training scenes."""
import numpy as np

TEAM_RGBA = ('1 .04 .04 1', '.04 .32 1 1')
LIT_RGBA = tuple(np.fromstring(color, sep=' ', dtype=np.float32) for color in TEAM_RGBA)
UNLIT_RGBA = (.12, .13, .15, 1.)
FRAME_RGBA = '.27 .33 .41 1'

# In MuJoCo, scene queries use material alpha while the RGB renderer honours
# the explicit geom RGBA. Keep the decals out of all non-image measurements.
MARKER_ASSET = """<asset>
    <material name="decal" rgba="1 1 1 0" specular="0"/>
    <material name="lightbar" rgba="1 1 1 0" specular="0" emission=".4"/>
</asset>"""
# Conversely, keep the original Sentry collision envelope queryable when
# drawing the more detailed visual panels in its place.
PROXY_ASSET = '<asset><material name="sentry_proxy" rgba="1 1 1 1"/></asset>'


def led_geom_ids(model, i):
    """Return just the eight side bars, excluding plate backs and glyphs."""
    try:
        model.body(f'cart_{i}_markers')
    except KeyError:
        # Standalone chassis fixtures can omit the visual-only child body.
        return np.empty(0, dtype=np.int32)
    return np.array([model.geom(f'cart_{i}_marker{face}_{side}').id
                     for face in range(4) for side in ('left', 'right')], dtype=np.int32)


def set_fiducial_lit(model, geom_ids, lit: bool, team: int):
    """Change only these bars. Both materials stay invisible to scene queries."""
    if not len(geom_ids):
        return
    model.geom_rgba[geom_ids] = LIT_RGBA[team] if lit else UNLIT_RGBA
    model.geom_matid[geom_ids] = model.material('lightbar' if lit else 'decal').id


def _vec(values):
    return ' '.join(f'{v:.12g}' for v in values)


def visual_box(name, pos, size, rgba, axes=(1, 0, 0, 0, 1, 0), material="decal"):
    return (f'<geom name="{name}" type="box" pos="{_vec(pos)}" size="{_vec(size)}" '
            f'xyaxes="{_vec(axes)}" rgba="{rgba}" material="{material}" mass="0" '
            'contype="0" conaffinity="0" group="0"/>')


def marker(name, team, face, normal, up=(0, 0, 1), panel_size=None):
    """Use local X outward, Y across the plate, Z up. Dimensions are in metres."""
    normal = np.asarray(normal)
    tangent = np.cross(up, normal)
    axes = (*normal, *tangent)

    def box(part, offset, side, size, rgba):
        pos = face + offset * normal + side * tangent
        material = 'lightbar' if part in ('left', 'right', 'glyph') else 'decal'
        return visual_box(f'{name}_{part}', pos, size, rgba, axes, material)

    parts = []
    if panel_size is not None:
        width, thickness, height = panel_size
        parts.append(box('panel', -thickness/2, 0, (thickness/2, width/2, height/2), FRAME_RGBA))
    parts.append(box('back', .004, 0, (.0003, .064, .029), '.035 .04 .045 1'))
    for side, direction in (('left', -1), ('right', 1)):
        parts.append(box(side, .0047, direction * .0675, (.0003, .0045, .0275), TEAM_RGBA[team]))
    parts.append(box('glyph', .0047, 0, (.0003, .016, .021), '1 1 1 1'))
    return ''.join(parts)


def cart_markers(name, team, half_size):
    """Match the sample/heavy shell faces in Cart.sides order."""
    parts = []
    for i, sign in enumerate((1, -1, -1, 1)):
        normal = sign * np.eye(3)[i % 2]
        parts.append(marker(f'{name}_marker{i}', team, half_size[i % 2] * normal, normal))
    return f'<body name="{name}_markers">{"".join(parts)}</body>'


def cross_markers(name, team, boxes):
    # First four panels in CAD order. Each exterior face lies on its shortest axis.
    parts = []
    for i, box in enumerate(boxes[:4]):
        center = np.asarray(box['pos'])
        axis = np.argmin(box['size'][:2])
        normal = np.eye(3)[axis] * np.sign(center[axis])
        face = center + normal * box['size'][axis]
        parts.append(marker(f'{name}_marker{i}', team, face, normal))
    return f'<body name="{name}_markers">{"".join(parts)}</body>'


def sentry_markers(name, team, boxes, plates):
    parts = []
    for i, plate in enumerate(plates):
        normal = np.asarray(plate['normal'])
        face = np.asarray(plate['center']) + normal * (plate['size'][1] / 2)
        parts.append(marker(f'{name}_marker{i}', team, face, normal, plate['up'], plate['size']))

    # The CAD collision envelope bridges the centre of each tilted panel.
    # Draw its rim on either side of the decal, leaving the solid boxes intact.
    gap = .072
    for box in boxes:
        if not box['name'].startswith('rim') or box['name'] == 'rim':
            continue
        size = np.array(box['size'])
        axis = np.argmax(size)
        size[axis] = (size[axis] - gap) / 2
        for side in (-1, 1):
            pos = np.array(box['pos'])
            pos[axis] += side * (gap + size[axis])
            parts.append(visual_box(f'{name}_visual_{box["name"]}_{side}', pos, size, FRAME_RGBA))
    return f'<body name="{name}_markers">{"".join(parts)}</body>'
