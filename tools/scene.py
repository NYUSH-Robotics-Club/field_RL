"""P0 diagnostic scene. The third-party UC geometry is optional and hash-pinned."""
import hashlib
import ssl
import truststore
from pathlib import Path
from urllib.request import urlopen
from zipfile import ZipFile

import mujoco as mj
import numpy as np

REVISION = "ffd1eb7d1d1a2d1654125d8f316fdb0fdac6d001"
SOURCE = f"https://codeload.github.com/CosmosMount/rmuc2027_mjarena/zip/{REVISION}"
CHECKSUM = "90777f66e705e0b16034c6317d110de485265c91d744fda8bcee9c8206e1a295"
PROJECT = Path(__file__).resolve().parents[1]
STEP = 0.002


def load_reference(archive):
    """Keep verified mesh data in memory. Do not extract or load upstream code."""
    assets = {}
    digest = hashlib.sha256()
    with ZipFile(archive) as z:
        selected = sorted(n for n in z.namelist()
                          if "/arena_mjcf/" in n and n.endswith((".xml", ".obj", ".msh", ".bin")))
        if len(selected) != 143 or sum(z.getinfo(k).file_size for k in selected) > 128 * 2**20:
            raise ValueError("Unexpected UC sample contents")
        for name in selected:
            key = name.split("/arena_mjcf/", 1)[1]
            data = z.read(name)
            digest.update(key.encode() + b"\0" + hashlib.sha256(data).digest())
            assets[key] = data
    if digest.hexdigest() != CHECKSUM:
        raise ValueError("UC sample checksum mismatch")
    return assets


def reference():
    path = PROJECT / ".cache" / f"{REVISION}.zip"
    if path.is_file():
        return load_reference(path)
    path.parent.mkdir(exist_ok=True)
    temporary = path.with_suffix(".part")
    print("Fetching fixed UC reference geometry from GitHub (about 34 MiB)...", flush=True)
    try:
        ctx = truststore.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        with urlopen(SOURCE, timeout=60, context=ctx) as stream, temporary.open("wb") as out:
            while block := stream.read(1024 * 1024):
                if out.tell() + len(block) > 64 * 2**20:
                    raise ValueError("Unexpected UC archive size")
                out.write(block)
        assets = load_reference(temporary)
        temporary.replace(path)
        return assets
    finally:
        temporary.unlink(missing_ok=True)


def cart(index, uc):
    x = (-1 if index % 2 == 0 else 1) * (11.9 - 1.3 * (index // 4))
    y = (-1 if (index // 2) % 2 == 0 else 1) * 1.85
    z = 0.188 if uc else 0.225
    parts = [f'<body pos="{x} {y} {z}"><freejoint/>',
             '<geom type="box" size=".30 .185 .055" mass="10" rgba=".22 .55 .78 1"/>']
    if index == 0:
        parts.append('<camera name="cartcam" pos=".16 0 .21" xyaxes="0 -1 0 .12 0 1" fovy="65"/>')
    for dx in (-.21, .21):
        for dy in (-.235, .235):
            parts.append(f"""<body pos="{dx} {dy} -.12">
                <joint type="slide" axis="0 0 1" range="-.04 .04" stiffness="4000" damping="35"/>
                <inertial pos="0 0 0" mass=".2" diaginertia=".0002 .0002 .0002"/>
                <body><joint type="hinge" axis="0 1 0" damping=".0004"/>
                <geom type="cylinder" size=".10 .035" quat="1 1 0 0" mass=".65"/>
                </body></body>""")
    return "".join(parts) + "</body>"


def make_model(n, assets=None):
    if n not in (1, 6, 10, 12):
        raise ValueError("Unexpected cart count")
    if assets:
        xml = assets["model.xml"].decode().replace(
            'offwidth="1400" offheight="900"/>',
            'offwidth="1920" offheight="1080"/><quality offsamples="0"/>')
    else:
        # A diagnostic flat floor, not a claimed competition map.
        xml = """<mujoco><option timestep=".002" integrator="implicitfast"/>
          <visual><global offwidth="1920" offheight="1080"/><quality offsamples="0"/></visual>
          <worldbody><light pos="0 0 8"/>
          <geom type="plane" size="16 8 .01" rgba=".26 .29 .32 1"/>
          <geom type="box" pos="0 0 .25" size=".3 3 .25" rgba=".9 .5 .14 1"/>
          </worldbody></mujoco>"""
    bodies = "".join(cart(i, assets is not None) for i in range(n))
    xml = xml.replace("</worldbody>", bodies + "</worldbody>")
    model = mj.MjModel.from_xml_string(xml, assets=assets)
    if model.nv != 14*n or model.opt.timestep != STEP:
        raise ValueError("Unexpected scene degrees of freedom or time step")
    return model


def rolling(model):
    data = mj.MjData(model)
    n = model.nv // 14
    speeds = np.where(np.arange(n) % 2 == 0, .9, -.9)
    data.qvel[::14] = speeds
    data.qvel.reshape(n, 14)[:, 7::2] = speeds[:, None] / .1
    mj.mj_step(model, data, nstep=175)
    return data
