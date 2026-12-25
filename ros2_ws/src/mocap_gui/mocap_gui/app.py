# Copyright 2026 Eduardo Carvalho
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math

from mocap_gui.ros_client import RosClientRuntime
from mocap_gui.ros_client import VALID_TRANSITIONS
import plotly.graph_objects as go
import streamlit as st


@st.cache_resource
def _get_runtime():
    return RosClientRuntime(camera_ids=[0, 1, 2, 3, 4])


def _fmt(val, suffix=''):
    if val is None or (isinstance(val, float) and math.isnan(val)):
        return 'N/A'
    return f'{val:.2f}{suffix}'


def _render_lifecycle_tab(client):
    st.subheader('Lifecycle & Stress-Test Controls')
    n_cams = st.number_input('Visible Camera Slots', min_value=2, max_value=8, value=4, step=1)

    core_nodes = ['coppeliasim_bridge', 'calibration_node', 'triangulator_node', 'metrics_node']
    cam_nodes = [f'cam_{i}' for i in range(int(n_cams))]

    for section, nodes in [('Core Nodes', core_nodes), ('Camera Nodes (Stress-Test)', cam_nodes)]:
        st.markdown(f'**{section}**')
        for node_name in nodes:
            state = client.get_lifecycle_state(node_name)
            allowed = VALID_TRANSITIONS.get(state, ())
            cols = st.columns([2.2, 1.4, 1, 1, 1, 1])
            cols[0].write(f'`/{node_name}`')
            cols[1].write(f'State: `{state}`')
            for idx, action in enumerate(('configure', 'activate', 'deactivate', 'cleanup')):
                if cols[idx + 2].button(
                    action.capitalize(),
                    key=f'{node_name}_{action}',
                    disabled=(action not in allowed),
                ):
                    ok, msg = client.change_lifecycle_state(node_name, action)
                    if ok:
                        st.success(f'{node_name}: {action} succeeded')
                        st.rerun()
                    else:
                        st.error(f'{node_name}: {msg}')

    st.divider()
    st.subheader('Dynamic Camera Parameters & Debug Feeds')
    target_cam = st.selectbox('Target Camera Node', cam_nodes)
    c1, c2, c3, c4 = st.columns(4)
    cutoff = c1.number_input('Cutoff', min_value=0, max_value=254, value=0, step=5)
    threshold = c2.number_input('Threshold', min_value=1, max_value=255, value=127, step=5)
    min_area = c3.number_input('Min Area (px)', min_value=1.0, max_value=500.0, value=2.0)
    debug_on = c4.checkbox('Publish Debug Image', value=False)

    if st.button('Apply Camera Parameters'):
        errors = []
        for pname, pval in [
            ('cutoff', int(cutoff)),
            ('threshold', int(threshold)),
            ('min_area', float(min_area)),
            ('publish_debug_image', bool(debug_on)),
        ]:
            ok, reason = client.set_remote_parameter(target_cam, pname, pval)
            if not ok:
                errors.append(f'{pname}: {reason}')
        if errors:
            st.error(f'Failed on /{target_cam}: ' + '; '.join(errors))
        else:
            st.success(f'Updated parameters on /{target_cam}')


def _render_calibration_tab(client):
    st.subheader('Extrinsic Calibration & World Reference')
    c1, c2, c3 = st.columns(3)
    duration = c1.number_input('Collect Duration (s)', min_value=1.0, max_value=120.0, value=15.0)
    ab_cm = c2.number_input('Wand AB (cm)', min_value=0.1, value=5.0)
    bc_cm = c3.number_input('Wand BC (cm)', min_value=0.1, value=10.0)

    b1, b2, b3 = st.columns(3)
    if b1.button('1. Collect Wand Frames', use_container_width=True):
        res, err = client.collect_wand(duration, expected_markers=3)
        st.info(err if err else res.message)
    if b2.button('2. Run Extrinsic Calibration', use_container_width=True):
        res, err = client.run_extrinsic(ab_cm * 1e-2, bc_cm * 1e-2)
        st.info(err if err else res.message)
    n_obs = b3.number_input('BA Observations', min_value=6, max_value=300, value=60, step=6)
    if st.button('3. Run Bundle Adjustment', use_container_width=True):
        res, err = client.run_bundle_adjustment(n_obs, ab_cm * 1e-2, bc_cm * 1e-2)
        st.info(err if err else res.message)

    st.divider()
    r1, r2, r3, r4 = st.columns(4)
    ox_cm = r1.number_input('Ref OX (cm)', min_value=0.1, value=7.5)
    oy_cm = r2.number_input('Ref OY (cm)', min_value=0.1, value=15.0)
    cam_a = r3.number_input('Pair Cam A', min_value=0, max_value=7, value=0)
    cam_b = r4.number_input('Pair Cam B', min_value=0, max_value=7, value=2)
    if st.button('4. Update World Reference', use_container_width=True):
        res, err = client.update_reference(ox_cm * 1e-2, oy_cm * 1e-2, cam_a, cam_b)
        st.info(err if err else res.message)

    st.divider()
    calib_path = st.text_input('Calibration YAML Path', value='/tmp/mocap_calibration.yaml')
    f1, f2 = st.columns(2)
    if f1.button('Save Calibration', use_container_width=True):
        res, err = client.calibration_file('save', calib_path)
        st.info(err if err else res.message)
    if f2.button('Load Calibration', use_container_width=True):
        res, err = client.calibration_file('load', calib_path)
        st.info(err if err else res.message)


def _render_live_tab(snap):
    st.subheader('3D Markers & Debug Feeds')
    fig = go.Figure()
    if snap['markers']:
        xs, ys, zs = zip(*snap['markers'])
        fig.add_trace(
            go.Scatter3d(
                x=xs, y=ys, z=zs, mode='markers', name='Triangulated', marker={'size': 6}
            )
        )
    if snap['ground_truth']:
        xs, ys, zs = zip(*snap['ground_truth'])
        fig.add_trace(
            go.Scatter3d(
                x=xs,
                y=ys,
                z=zs,
                mode='markers',
                name='Ground Truth',
                marker={'size': 5, 'symbol': 'diamond'},
            )
        )
    fig.update_layout(height=480, margin={'l': 0, 'r': 0, 't': 20, 'b': 0})
    st.plotly_chart(fig, use_container_width=True)

    if snap['debug_images']:
        st.markdown('**Active Camera Debug Feeds**')
        cols = st.columns(min(4, len(snap['debug_images'])))
        for idx, (cid, raw_jpeg) in enumerate(sorted(snap['debug_images'].items())):
            cols[idx % len(cols)].image(raw_jpeg, caption=f'cam_{cid}', use_container_width=True)


def _render_metrics_tab(client, snap):
    st.subheader('Real-Time Accuracy & Performance Metrics')
    m = snap['metrics']
    if m is None:
        st.warning('Waiting for /mocap/metrics...')
    else:
        r1 = st.columns(4)
        r1[0].metric('Active Cameras', m['active_cameras'])
        r1[1].metric('RMSE', _fmt(m['rmse_mm'], ' mm'))
        r1[2].metric('MAE', _fmt(m['mae_mm'], ' mm'))
        r1[3].metric('Max Error', _fmt(m['max_error_mm'], ' mm'))

        r2 = st.columns(4)
        r2[0].metric('Effective FPS', _fmt(m['fps'], ' Hz'))
        r2[1].metric('Latency', _fmt(m['latency_ms'], ' ms'))
        r2[2].metric('Jitter', _fmt(m['jitter_ms'], ' ms'))
        recall_str = _fmt(m['detection_rate'], '%')
        prec_str = _fmt(m['precision'], '%')
        r2[3].metric('Recall / Prec', f'{recall_str} / {prec_str}')

        r3 = st.columns(2)
        r3[0].metric('Cam Pose Trans Error', _fmt(m['cam_trans_mm'], ' mm'))
        r3[1].metric('Cam Pose Rot Error', _fmt(m['cam_rot_deg'], ' deg'))

    if snap['history']:
        fig = go.Figure()
        fig.add_trace(go.Scatter(y=[h['rmse_mm'] for h in snap['history']], name='RMSE (mm)'))
        fig.add_trace(
            go.Scatter(y=[h['latency_ms'] for h in snap['history']], name='Latency (ms)')
        )
        fig.update_layout(height=300, margin={'l': 0, 'r': 0, 't': 20, 'b': 0})
        st.plotly_chart(fig, use_container_width=True)

    st.divider()
    e1, e2 = st.columns(2)
    out_dir = e1.text_input('Export Directory', value='/tmp/mocap_metrics')
    prefix = e2.text_input('Report Prefix', value='benchmark')
    if st.button('Export CSV & JSON Benchmark Report', use_container_width=True):
        res, err = client.export_metrics(out_dir, prefix)
        st.info(err if err else f'{res.message}: {res.csv_path} | {res.json_path}')


def main():
    st.set_page_config(page_title='VirtualMoCap ROS 2 Arena', layout='wide')
    st.title('VirtualMoCap ROS 2 Arena')

    runtime = _get_runtime()
    client = runtime.node
    snap = client.snapshot()

    if st.sidebar.button('Refresh Live Data'):
        st.rerun()

    t1, t2, t3, t4 = st.tabs(['Lifecycle & Cameras', 'Calibration', '3D & Debug', 'Metrics'])
    with t1:
        _render_lifecycle_tab(client)
    with t2:
        _render_calibration_tab(client)
    with t3:
        _render_live_tab(snap)
    with t4:
        _render_metrics_tab(client, snap)


if __name__ == '__main__':
    main()
