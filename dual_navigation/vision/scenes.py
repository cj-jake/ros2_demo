"""Generate labeled tabletop views for training/evaluation; never used by detect."""

import numpy as np


def render_scenes(scene_ids, seed, views, width=160, height=120):
    import mujoco

    # One renderer for the entire split. Mocap bodies let each scene have a
    # different layout without recompiling the model or recreating GL contexts.
    shapes = [("box", ".064 .052 .050"), ("box", ".052 .047 .040"),
              ("sphere", ".055"), ("cylinder", ".052 .040")]
    bodies = "".join(
        f'<body mocap="true"><geom name="g{i}" type="{kind}" size="{size}"/></body>'
        for i, (kind, size) in enumerate(shapes))
    xml = f"""<mujoco><visual><global offwidth="{width}" offheight="{height}"/>
      <quality shadowsize="512"/></visual><worldbody>
      <light pos="-.4 -.6 1.4" dir=".2 .2 -1" directional="true"/>
      <geom name="table" type="plane" size="2 2 .02"/>
      {bodies}</worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    geom_ids = np.array([model.geom(f"g{i}").id for i in range(len(shapes))])
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0, 0, 0.035)
    with mujoco.Renderer(model, height, width) as renderer:
        for scene_id in scene_ids:
            rng = np.random.default_rng([seed, int(scene_id)])
            kind = int(scene_id) % 8
            # Kinds 0–3: unique; 4: no blue; 5–6: same-color wrong shape;
            # 7: two blue boxes, so the expected instance mask is empty.
            blue = ([0], [1], [0, 2], [1, 3], [], [2], [3], [0, 1])[kind]
            palette = [[.83, .12, .07], [.16, .67, .11], [.87, .57, .1],
                       [.07, .66, .68], [.61, .16, .62], [.35, .36, .39]]
            table = rng.uniform(.15, .65)
            model.geom("table").rgba[:3] = table * rng.uniform(.74, 1.18, 3)
            model.light_diffuse[0] = rng.uniform(.45, .95)
            positions = np.array([[-.16, -.095], [.16, -.095], [-.16, .095], [.16, .095]])
            if kind != 7:
                rng.shuffle(positions)
            for i, geom in enumerate(geom_ids):
                color = palette[rng.integers(len(palette))]
                if i in blue:
                    color = rng.uniform([.015, .045, .58], [.13, .29, .98])
                model.geom_rgba[geom, :3] = color
                data.mocap_pos[i, :2] = positions[i] + rng.uniform(-.025, .025, 2)
                data.mocap_pos[i, 2] = [.050, .040, .055, .040][i]
                yaw = rng.uniform(-np.pi, np.pi) / 2
                data.mocap_quat[i] = (np.cos(yaw), 0, 0, np.sin(yaw))
            mujoco.mj_forward(model, data)
            for view in range(views):
                camera.azimuth = rng.uniform(-125, -55)
                camera.elevation = rng.uniform(-88, -39)
                camera.distance = rng.uniform(.64, .89)
                renderer.update_scene(data, camera=camera)
                rgb = renderer.render().copy()
                renderer.enable_segmentation_rendering()
                renderer.update_scene(data, camera=camera)
                seg = renderer.render()
                renderer.disable_segmentation_rendering()
                geom = np.where(seg[..., 1] == mujoco.mjtObj.mjOBJ_GEOM, seg[..., 0], -1)
                blue_ids = geom_ids[blue]
                box_ids = geom_ids[[i for i in blue if i < 2]]
                blue_mask = np.isin(geom, blue_ids)
                boxes = np.isin(geom, box_ids)
                target = boxes if len(box_ids) == 1 else np.zeros_like(boxes)
                yield int(scene_id), view, rgb, blue_mask, boxes, target
