#! /usr/bin/env python

""" `mujoco_engine.py`

    @author:  Jack (Jianxiang) Xu
        Contacts    : projectbyjx@gmail.com
        Last edits  : July 27, 2022

    @description:
        This library will initiate an Engine that handles updates and rendering
        Last edits  : Nov 28, 2023 (Tim van Meijel)
"""

#===================================#
#  I M P O R T - L I B R A R I E S  #
#===================================#

# python libraries:

import signal

# python 3rd party libraries:
import numpy as np
import mujoco
import cv2
import imageio
from cv_bridge import CvBridge, CvBridgeError

import rospy

from rosgraph_msgs.msg import Clock
# 2026-11-14: simulation hold requested by a controller node ("/mujoco/hold", see "_hold_active")
from std_msgs.msg import Bool
from std_msgs.msg import Float64MultiArray   # 2026-11-23: the hold acknowledgement (/mujoco/hold_ack)
import os as _os
import time as _wall_time

# custom libraries:
import mujoco_viewer

# local libraries:
from mujoco_engine.core_engine.wrapper.core import MjData, MjModel

# import publisher and subscriber for migration with ros
from mujoco_engine.core_engine.state_pub_mujoco import StatePublisherMujoco
from mujoco_engine.core_engine.control_commands import ControlCommand
from mujoco_engine.core_engine.effort_control_commands import EffortControlCommand

# For running the MuJoCo viewer on a separate process
from multiprocessing import Process, Queue
import os

from scipy.spatial.transform import Rotation as R

from std_msgs.msg import Float64
from sensor_msgs.msg import CompressedImage

class _NoViewer:
    # 2026-11-19 (headless mode, see Mujoco_Engine.__init__ "headless"): stands in for the MuJoCo viewer when no window is opened. Every
    # viewer call the engine makes (process_safe, update_safe, render_safe, is_key_registered_to_pause_program_safe, ...) is a no-op that
    # returns False, so the engine never pauses on a key, never renders, and steps the physics exactly as with the viewer.
    def __getattr__(self, name):
        return lambda *args, **kwargs: False

# # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # #
# # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # #
# #        ___           ___         ___          ___           ___           ___       # #
# #       /__/\         /__/\       /  /\        /  /\         /  /\         /  /\      # #
# #      |  |::\        \  \:\     /  /:/       /  /::\       /  /:/        /  /::\     # #
# #      |  |:|:\        \  \:\   /__/::\      /  /:/\:\     /  /:/        /  /:/\:\    # #
# #    __|__|:|\:\   ___  \  \:\  \__\/\:\    /  /:/  \:\   /  /:/  ___   /  /:/  \:\   # #
# #   /__/::::| \:\ /__/\  \__\:\    \  \:\  /__/:/ \__\:\ /__/:/  /  /\ /__/:/ \__\:\  # #
# #   \  \:\~~\__\/ \  \:\ /  /:/     \__\:\ \  \:\ /  /:/ \  \:\ /  /:/ \  \:\ /  /:/  # #
# #    \  \:\        \  \:\  /:/      /  /:/  \  \:\  /:/   \  \:\  /:/   \  \:\  /:/   # #
# #     \  \:\        \  \:\/:/      /__/:/    \  \:\/:/     \  \:\/:/     \  \:\/:/    # #
# #      \  \:\        \  \::/       \__\/      \  \::/       \  \::/       \  \::/     # #
# #       \__\/         \__\/                    \__\/         \__\/         \__\/      # #
# #                                                                                     # #
# # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # #
# # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # # #

#=======================#
#  D E F I N I T I O N  #
#=======================#
class MuJoCo_Engine_InterruptException(Exception):
    pass

class Mujoco_Engine:
    #===================#
    #  C O N S T A N T  #
    #===================#
    _camera_config = {
        # "camera/zed/L": {"width": 1280, "height":720, "fps": 60, "id":1},
        # "camera/zed/R": {"width": 1280, "height":720, "fps": 60, "id":0},
        "camera/intel/rgb": {"width": 1280, "height":720, "fps": 60, "id":0}
    }
    _camera_views = {}
    _IC_state = None
    _core = None
    _viewport        = {"width": 1920, "height":1080}
    
    #===============================#
    #  I N I T I A L I Z A T I O N  #
    #===============================#
    def __init__(self,  
        xml_path, rate_Hz, rate_scene,
        camera_config=None, 
        name="DEFAULT", 
        CAMERA_V_FACTOR=3,
        write_to = None,
        robot_list = None,
        if_camera_preview = False,
        if_viewport_preview = True,
        viewport = None,
        headless = False
    ):
        signal.signal(signal.SIGTERM, self._signal_handler)
        signal.signal(signal.SIGINT, self._signal_handler)
        self.clock_pub = rospy.Publisher('/clock', Clock, queue_size=10)
        # 2026-11-14: simulation hold. A controller node publishes True on "/mujoco/hold" when a result it needs at the current
        # simulated time (e.g. a Cart-MPC plan) has not arrived yet, and False when it has. While held, the engine does not step the
        # physics or run the base PID, but keeps publishing "/clock" (unchanged), so the ROS clock, which follows "/clock", is
        # paused too. Safety: a hold is released by the engine after "/mujoco/max_hold_wall_time" seconds of wall time
        # (default 30 s), so that a node that dies while holding cannot freeze the simulation. Nothing publishes on "/mujoco/hold"
        # unless a node is written to: older pipelines are unaffected.
        self._hold = False
        self._hold_since_wall = 0.0
        self._hold_timed_out = False
        self._max_hold_wall_time = float(rospy.get_param('/mujoco/max_hold_wall_time', 30.0))
        self._hold_sub = rospy.Subscriber('/mujoco/hold', Bool, self._hold_callback, queue_size=10)
        # 2026-11-23 (user: "Then we need a handshake. When a pause command is sent, a reply should be sent back saying that the pause
        # is in effect. For unpausing, a handshake may not be necessary." - step 1, measure only): when a hold request (True) arrives,
        # the simulated time of its arrival is noted; when the hold first takes effect in _update (the physics stops stepping), the
        # engine publishes "/mujoco/hold_ack" (std_msgs/Float64MultiArray) [n, t_request_arrived, t_hold_in_effect] (n = the hold's
        # number, 1, 2, ..; times = simulated seconds, mj_data.time) and appends the same row to "<ROS_LOG_DIR>/hold_ack.csv"
        # (/mujoco/hold_ack_log overrides the path; empty = no file). t_hold_in_effect - t_request_arrived = the simulated time that passed
        # between the request reaching the engine and the pause. NOTHING ELSE CHANGES: the physics, the hold itself and its release are
        # as before (no node waits for the acknowledgement yet). Example row: 17, 1.712, 1.713 (one 1 ms step stepped after the request).
        self._hold_n = 0
        self._hold_req_sim = None
        self._hold_ack_pub = rospy.Publisher('/mujoco/hold_ack', Float64MultiArray, queue_size=10)
        _ld = _os.environ.get('ROS_LOG_DIR', '')
        self._hold_ack_log = rospy.get_param('/mujoco/hold_ack_log', (_ld + '/hold_ack.csv') if _ld else '')
        if self._hold_ack_log:
            try:
                with open(self._hold_ack_log, 'w') as _f: _f.write('n,t_request_arrived,t_hold_in_effect\n')
            except Exception:
                self._hold_ack_log = ''
        ## Init Configs:
        if camera_config:
            self._camera_config = (camera_config) # override if given
        if viewport:
            self._viewport = viewport
        self.xml_path = xml_path
        self._name = name
        self._rate_Hz = rate_Hz
        self._rate_scene = rate_scene
        # Write camera images to a folder
        self._write_to = write_to
        # Which robot joints and bodies should be published
        self._robot_list = robot_list
        # Camera view
        self.if_camera_preview = if_camera_preview
        # Port view
        self.if_viewport_preview = if_viewport_preview
        # 2026-11-19 (user: run several MuJoCo simulations at once; their rendering through one X display was the bottleneck: one run 0.3x
        # real time, three at once 0.1x each): headless = no viewer window, no viewport / camera capture, no video files, no image topics.
        # The physics, the controllers, "/clock" and the hold are unchanged. Off by default (existing launches as before); on with the
        # argument, or the rosparam "/mujoco/headless", or the environment variable MUJOCO_HEADLESS=1 (read in main.py).
        self.headless = bool(headless)
        if self.headless:
            self.if_viewport_preview = False
            self.if_camera_preview = False

        # Create publishers to publish camera view
        self.pub_rear_cam = rospy.Publisher('/mujoco/camera/compressed',CompressedImage,queue_size=1)
        # Create publishers to publish camera view
        self.pub_viewport = rospy.Publisher('/mujoco/viewport/compressed',CompressedImage,queue_size=1)
        # To convert open  CV images to an ecoding that can be passed to ros message image.
        self.bridge = CvBridge()

        # Calculate rendering freq
        self.steps_per_render = round(float(self._rate_Hz)/float(self._rate_scene))
        self.i = 0
        self.last_render = rospy.Time.now()

        # Initial Summit-base yaw angular-displacement
        self.summit_initial_theta = 0.0
        # Initial Fetch-base yaw angular-displacement
        self.fetch_initial_theta = 0.0
        # Initial Forklift-base yaw angular-displacement
        self.forklift_initial_theta = 0.0

        ## Initiate MJ
        self.mj_model = MjModel.from_xml_path(xml_path=self.xml_path)
        self.mj_data = MjData(self.mj_model)
        # 2026-11-23 (step 14; user: caster start angles "60 and 120 deg sound reasonable" + "You also wanted 90 and 180 degs, right?"): the cart's
        # front casters can START swivelled. rosparam "/mujoco/caster_start_angle_deg" (degrees; unset or 0 = as before, both casters
        # trailing straight) sets the angle of both swivel joints "cart/C_swivel_hub" and "cart/C2_swivel_hub" (the jointpos sensors
        # "joint_pos_cart_swivel_C/C2"; theta relative to the cart, 0 = the wheel trailing behind its swivel axis, 180 = the wheel leading)
        # once, here, before the first physics step; mj_forward then makes positions, sensors and contacts consistent. E.g. 90: both wheels
        # sideways (+90 deg about the swivel axis, z up). Nothing else changes; the casters swivel freely from there.
        _ca = float(rospy.get_param('/mujoco/caster_start_angle_deg', 0.0) or 0.0)
        if _ca != 0.0:
            _m = self.mj_model._model; _d = self.mj_data._data
            for _jn in ('cart/C_swivel_hub', 'cart/C2_swivel_hub'):
                _j = mujoco.mj_name2id(_m, mujoco.mjtObj.mjOBJ_JOINT, _jn)
                if _j < 0: raise RuntimeError('MuJoCo engine: /mujoco/caster_start_angle_deg set but the model has no joint %s' % _jn)
                _d.qpos[_m.jnt_qposadr[_j]] = np.radians(_ca)
            mujoco.mj_forward(_m, _d)
            rospy.loginfo('MuJoCo engine: both front casters start at %.1f deg (swivel angle, 0 = trailing straight)' % _ca)
        # 2026-11-25 (user: "Go ahead." on putting the grip torque fitted on the robot into MuJoCo's cart): the tool holder's vertical swivel
        # "wam/tool/holder_yaw" (the two prongs cradling the handle turn freely about it; model: stiffness 0.5 N m/rad, damping 0.001) gets the
        # torsional stiffness and damping fitted on five robot turn-2 runs (cart_mpc step_tools/cart_yaw_replay_V3.py: the MPC's cart model
        # with the measured hand motion over-predicted the cart's rotation 1.3-1.5x; a torque -k (handle yaw - hand yaw) - c (rate difference)
        # brought it to 0.96-1.02 with k 40 N m/rad, c 5 N m s/rad). On the robot that spring is mostly the handle's flex (the handle end
        # bends back 2-3 cm in hard turns = 4-6 deg) plus the swivel's own stiffness; MuJoCo's handle is rigid, so all of it goes on the
        # swivel (springs in series with almost no mass between them). rosparam "/mujoco/grip_swivel" = [k (N m/rad), c (N m s/rad)]; unset =
        # the model's values, unchanged. The spring's rest angle stays the model's springref (0: prongs square to the wrist, as at the grasp).
        _gs = rospy.get_param('/mujoco/grip_swivel', None)
        if _gs:
            _m = self.mj_model._model
            _j = mujoco.mj_name2id(_m, mujoco.mjtObj.mjOBJ_JOINT, 'wam/tool/holder_yaw')
            if _j < 0: raise RuntimeError('MuJoCo engine: /mujoco/grip_swivel set but the model has no joint wam/tool/holder_yaw')
            _k, _c = float(_gs[0]), float(_gs[1])
            _old = (float(_m.jnt_stiffness[_j]), float(_m.dof_damping[_m.jnt_dofadr[_j]]))
            _m.jnt_stiffness[_j] = _k; _m.dof_damping[_m.jnt_dofadr[_j]] = _c
            rospy.loginfo('MuJoCo engine: grip swivel wam/tool/holder_yaw stiffness %.3f -> %.3f N m/rad, damping %.4f -> %.4f N m s/rad' % (_old[0], _k, _old[1], _c))
        self.state_pub = StatePublisherMujoco(self.mj_data, self.mj_model, self._robot_list)
        self.pub_time = rospy.Publisher('/simtime',Float64,queue_size=1)
        self.simtime = Float64()
        # Effort-controllers (manipulators like WAM)
        self.effort_control_commands = EffortControlCommand(self.mj_data)
        # Summit
        if (self._robot_list[0]):
            self.summit_base_name = "smt"
            self.summit_cmd_vel_topic_name = "uwarl/robotnik_base_control/cmd_vel"
            self.summit_control_commands = ControlCommand(self.mj_data,self.summit_cmd_vel_topic_name)
            # Get original pose of the MB
            id_new = self.mj_model.name2id('waterloo_steel','body')

            quaternion_vec = R.from_quat(np.array([self.mj_model.body_quat[id_new][1],
                                                   self.mj_model.body_quat[id_new][2],
                                                   self.mj_model.body_quat[id_new][3],
                                                   self.mj_model.body_quat[id_new][0]]))
            rot_mat = quaternion_vec.as_matrix()
            self.summit_initial_theta = np.arctan2(rot_mat[1,0],rot_mat[0,0])

        # Non-Holonomic bodies
        # Fetch
        if (self._robot_list[1]):
            self.fetch_base_name = "fetch"
            self.fetch_cmd_vel_topic_name = "fetch/fetch_base_control/cmd_vel"
            self.fetch_control_commands = ControlCommand(self.mj_data,self.fetch_cmd_vel_topic_name)
            # Get original pose of the Fetch
            id_new = self.mj_model.name2id('fetch_1','body')

            quaternion_vec = R.from_quat(np.array([self.mj_model.body_quat[id_new][1],
                                                   self.mj_model.body_quat[id_new][2],
                                                   self.mj_model.body_quat[id_new][3],
                                                   self.mj_model.body_quat[id_new][0]]))
            rot_mat = quaternion_vec.as_matrix()
            self.fetch_initial_theta = np.arctan2(rot_mat[1,0],rot_mat[0,0])

        # Forklift
        if (self._robot_list[2]):
            self.forklift_base_name = "fork_lift"
            self.forklift_cmd_vel_topic_name = "fork_lift/forklift_base_control/cmd_vel"
            self.forklift_control_commands = ControlCommand(self.mj_data,self.forklift_cmd_vel_topic_name)
            # Get original pose of the Forklift
            id_new = self.mj_model.name2id('fork_lift_1','body')

            quaternion_vec = R.from_quat(np.array([self.mj_model.body_quat[id_new][1],
                                                   self.mj_model.body_quat[id_new][2],
                                                   self.mj_model.body_quat[id_new][3],
                                                   self.mj_model.body_quat[id_new][0]]))
            rot_mat = quaternion_vec.as_matrix()
            self.forklift_initial_theta = np.arctan2(rot_mat[1,0],rot_mat[0,0])

        # Initialized current Summit-base twist
        self.summit_currentx_vel = 0.0
        self.summit_currenty_vel = 0.0
        self.summit_currenttheta_vel = 0.0
        self.summit_current_whl_vel = np.zeros((4,1))
        # Initialized current Fetch-base twist
        self.fetch_currentx_vel = 0.0
        self.fetch_currenty_vel = 0.0
        self.fetch_currenttheta_vel = 0.0
        # Initialized current Forklift-base twist
        self.forklift_currentx_vel = 0.0
        self.forklift_currenty_vel = 0.0
        self.forklift_currenttheta_vel = 0.0

        # Initialized current Summit-base yaw angular-displacement
        self.summit_current_theta = 0.0
        # Initialized current Fetch-base yaw angular-displacement
        self.fetch_current_theta = 0.0
        # Initialized current Forklift-base yaw angular-displacement
        self.forklift_current_theta = 0.0

        ## MJ Viewer:
        if self.headless:   # 2026-11-19: no window; the stand-in answers every viewer call with a no-op
            self.mj_viewer = _NoViewer()
            rospy.loginfo("MuJoCo engine: headless (no viewer, no rendering)")
        else:
          self.mj_viewer = mujoco_viewer.MujocoViewer(self.mj_model._model, self.mj_data._data, 
            title="Mujoco-Engine", 
            sensor_config=self._camera_config,
            window_size=(self._viewport["width"], self._viewport["height"]),
        )
        # if len(self._camera_config):
        #     self.mj_viewer_off = mujoco_viewer.MujocoViewer(self.mj_model, self.mj_data, width=800, height=800, title="camera-view")
        # self._t_update = time.time()
        
        # cv2 window (2026-11-19: not in headless mode)
        if not self.headless:
            cv2.startWindowThread()
        self.h_min = np.Infinity
        self.width = 0
        for camera, config in self._camera_config.items():
            self.h_min = int(min(config["height"]/CAMERA_V_FACTOR, self.h_min))
            # Sum up width
            self.width += config["width"]
        
        # Start video capture (2026-11-19: not in headless mode, where nothing is captured; several engines at once would also all
        # write the same two files)
        if self.headless:
            self.camera_video = None
            self.viewport_video = None
        else:
            self.camera_video = cv2.VideoWriter(self._write_to+'/camera.avi',  
                                                cv2.VideoWriter_fourcc(*'MJPG'), 
                                                self._rate_scene, (self.width,self.h_min))
            self.viewport_video = cv2.VideoWriter(self._write_to+'/viewport.avi',  
                                                  cv2.VideoWriter_fourcc(*'MJPG'), 
                                                  self._rate_scene, (self._viewport["width"], self._viewport["height"]))

        # # Initialize the queues
        # # Queue of in-coming MuJoCo data
        # self.queue_muj_data = Queue()
        # # self.queue_muj_data.put(self.mj_data._data)
        
        # # Viewer
        # p_viewer = Process(target=self.muj_viewer, args=(self.queue_muj_data,))
        
        # # Start the process:
        # # To render
        # p_viewer.start()
        # rospy.loginfo("Start rendering ...")

        
    #==================================#
    #  P U B L I C    F U N C T I O N  #
    #==================================#
    def shutdown(self):
        print("[Job_Engine::{}] Program killed: running cleanup code".format(self._name))
        self.mj_viewer._on_terminate_safe()
        cv2.destroyAllWindows()
            
    def is_shutdown(self):
        try:
            return False
        except MuJoCo_Engine_InterruptException:
            self.shutdown()
            return True
    
    #====================================#
    #  P R I V A T E    F U N C T I O N  #
    #====================================#    
    def _signal_handler(self, signum, frame):
        raise MuJoCo_Engine_InterruptException
    
    def _internal_engine_update(self):
        self._update()

    def _apply_caster_scrub(self):
        # 2026-11-15 (user: the turning resistance measured on the hardware): scrub torque of the cart's swivel casters, fitted on the robot
        # (run 2026_11_04_0): M = M0 * w * a / sqrt((w a)^2 + v^2 + eps^2) per caster, w the caster hub's absolute yaw rate (rad/s), v its
        # wheel's rolling speed (m/s): full M0 at rest, fading while the wheel rolls. Applied as an external torque about the world vertical on
        # each hub body (as the ground's friction), opposing w. Active only when the model has the custom numerics "caster_scrub_M0" (N m per
        # caster), "caster_scrub_a" (m), "caster_scrub_eps" (m/s), written by "cart_mpc/script/mujoco_cart_V4.py"; hub / wheel bodies
        # "cart/swivel_hub/C_link" + "cart/whl/FC_link" and, if present, "cart/swivel_hub/C2_link" + "cart/whl/FC2_link".
        if not hasattr(self, '_scrub'):
            m = self.mj_model._model; self._scrub = None
            try:
                M0 = float(m.numeric('caster_scrub_M0').data[0]); a = float(m.numeric('caster_scrub_a').data[0]); eps = float(m.numeric('caster_scrub_eps').data[0])
            except Exception:
                return
            pairs = []
            for hub, whl in (('cart/swivel_hub/C_link', 'cart/whl/FC_link'), ('cart/swivel_hub/C2_link', 'cart/whl/FC2_link')):
                try: pairs.append((m.body(hub).id, m.body(whl).id))
                except Exception: pass
            # 2026-11-18 (user: step 12, "make the plant follow the fitted law"): optional "caster_scrub_law" = 1: the cart-rate law of the MPC
            # ("cart_mpc_V30"), one equivalent centred caster on the CART's yaw rate, applied as a yaw torque on "cart/base_link":
            # Where the caster trail d is used (2026-11-19, user: "the original cart model never cared about trail-length ... add the explanation
            # on where the trail-length value is being actively used: in deriving the caster's rate of rotation w.r.t the cart's yaw-rate"):
            # the caster acts on the cart only through the force at its pivot (massless, free swivel: no torque passes the swivel axis), of size
            # M / d (the scrub torque M at the contact balanced by the side force times the trail). So in the FORCE the trail only appears as the
            # ratio M0 / d, which a fit or an estimator cannot split: it identifies M0 / d (a force scale, N). The trail is ACTIVELY used in one place
            # only: the caster's rate of rotation relative to the cart, from the no-lateral-slip kinematics of the pivot A = (L, y_c):
            #     phi_dot = (w L cos(theta) - (v - w y_c) sin(theta)) / d   (the wheel's world heading rate),   theta_dot = phi_dot - w
            # (theta = the wheel's rolling direction relative to the cart's x axis). It sets how fast a caster realigns (e.g. after a reversal),
            # hence the direction of its force (perpendicular to the wheel) and its own swivel rate, which the per-caster scrub law uses.
            # In this cart-rate law d enters only as L / trail (M0 / trail). In the per-hub law (MuJoCo's swivel joints) the caster's own
            # swivel rate comes from the simulated caster itself, whose physical trail (the cart model's caster wheel offset) is what d acts through.
            #   M_cart = -M0 (L / trail) w a / sqrt((w a)^2 + v_x^2 + v_y^2 + (L w)^2 + eps^2),  w the cart's yaw rate, (v_x, v_y) its origin's
            #   velocity, L "caster_scrub_swivel_ahead" (m), trail "caster_scrub_trail" (m), M0 for both casters together. The hubs get no torque.
            # Missing or 0: the per-hub law above (the default, unchanged).
            law = 0; L = trail = 0.0; base = -1
            try: law = int(round(float(m.numeric('caster_scrub_law').data[0])))
            except Exception: law = 0
            if law == 1:
                L = float(m.numeric('caster_scrub_swivel_ahead').data[0]); trail = float(m.numeric('caster_scrub_trail').data[0]); base = m.body('cart/base_link').id
            self._scrub = (M0, a, eps, pairs, np.zeros(6), law, L, trail, base)
            if law == 1:
                rospy.loginfo("MuJoCo engine: caster scrub, cart-rate law: M0 %.3f N m (both casters), a %.3f m, eps %.4f m/s, swivel %.3f m ahead, trail %.3f m" % (M0, a, eps, L, trail))
            else:
                rospy.loginfo("MuJoCo engine: caster scrub M0 %.3f N m per caster, a %.3f m, eps %.4f m/s on %d casters" % (M0, a, eps, len(pairs)))
        if self._scrub is None:
            return
        M0, a, eps, pairs, v6, law, L, trail, base = self._scrub; m = self.mj_model._model; d = self.mj_data._data
        if law == 1:
            if not hasattr(self, '_cflip_law1_checked'):   # 2026-11-28: the caster flip scrub needs the per-hub law (warned once)
                self._cflip_law1_checked = True
                try: p_ = rospy.get_param('/mujoco/caster_flip_scrub', None)
                except Exception: p_ = None
                if p_: rospy.logwarn("MuJoCo engine: /mujoco/caster_flip_scrub ignored (the cart-rate scrub law has no per-caster state)")
                self._caster_align_cfg()   # 2026-11-28: /mujoco/caster_align is not available with this law either (it warns once)
                self._line_contact_cfg()   # 2026-11-28: nor /mujoco/wheel_line_contact (it warns once)
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, base, v6, 0); w = v6[2]; vx, vy = v6[3], v6[4]
            d.xfrc_applied[base, 3:6] = [0.0, 0.0, -M0*(L/trail)*w*a/np.sqrt((w*a)**2 + vx**2 + vy**2 + (L*w)**2 + eps**2)]
            return
        fac = self._scrub_noise_factors(float(d.time), len(pairs))   # 2026-11-24: 1 for every caster unless /mujoco/caster_scrub_noise is set
        lc_ = self._line_contact_cfg()   # 2026-11-28: the wheel line contact (/mujoco/wheel_line_contact): M0 := M_caster; unset: None, as before
        if lc_ is not None:
            M0 = lc_['M_caster']
            hn_ = self._line_hub_noise(lc_, float(d.time))   # the hubs' random torques (N m), one per caster
        ca_ = self._caster_align_cfg()   # 2026-11-28: the caster alignment law (/mujoco/caster_align): M0 x m0_scale while active; unset: M0
        if ca_ is not None:
            M0 = M0*ca_['m0_scale']
        flip = self._caster_flip_factors(m, d, pairs)   # 2026-11-28: None (the law above unchanged) unless /mujoco/caster_flip_scrub is set
        for i_c, (hb, wb) in enumerate(pairs):
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, hb, v6, 0); w = v6[2]
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, wb, v6, 0); v = np.hypot(v6[3], v6[4])
            if lc_ is not None:   # 2026-11-28: line contact: M_caster x the other factors x the static factor(w), + the hub's random torque
                f_ = fac[i_c]*(1.0 if flip is None else flip[i_c])*self._line_static_factor(w, lc_['r_s'], lc_['w_s'])
                d.xfrc_applied[hb, 3:6] = [0.0, 0.0, -M0*f_*w*a/np.sqrt((w*a)**2 + v**2 + eps**2) + hn_[i_c]]
            elif flip is None:
                d.xfrc_applied[hb, 3:6] = [0.0, 0.0, -M0*fac[i_c]*w*a/np.sqrt((w*a)**2 + v**2 + eps**2)]
            else:
                d.xfrc_applied[hb, 3:6] = [0.0, 0.0, -M0*fac[i_c]*flip[i_c]*w*a/np.sqrt((w*a)**2 + v**2 + eps**2)]

    @staticmethod
    def _caster_flip_cos(p_hub, p_whl, v_pivot):
        # 2026-11-28: (v_roll, v_perp, cos_delta) of one caster from the world positions of its pivot (the hub body's frame origin = the swivel
        # joint) and of its wheel (the wheel body's frame origin = the wheel's centre, the trail away from the pivot), and the pivot's world
        # velocity. The wheel's rolling direction e = the horizontal unit vector FROM THE WHEEL TO THE PIVOT: a caster that trails its pivot
        # (the normal rolling state) has its pivot moving along +e (v_roll > 0, cos_delta -> +1); a caster pushed backwards, which still has
        # to flip round, has v_roll < 0 (cos_delta -> -1). v_perp = the pivot's horizontal speed across e (its sign does not matter).
        ex, ey = p_hub[0] - p_whl[0], p_hub[1] - p_whl[1]; n = np.hypot(ex, ey)
        ex, ey = ex / n, ey / n
        v_roll = v_pivot[0]*ex + v_pivot[1]*ey; v_perp = -v_pivot[0]*ey + v_pivot[1]*ex
        return v_roll, v_perp, v_roll / np.sqrt(v_roll**2 + v_perp**2 + 0.02**2)

    def _caster_flip_factors(self, m, d, pairs):
        # 2026-11-28 (user: "Steps 2 and 3." answering the proposal: "2. Model: make the caster flip resistance stronger and longer in the MPC's
        # model after a change to reverse ... 3. Step 17: add a variant that puts the unexplained yaw torque into the flip phase"): optional
        # CASTER FLIP SCRUB, in the plant (the MPC's own variant: cart_mpc_V32_3_22 / caster_model_V2, set entry mpc_scrub_flip_gain). On the
        # robot (runs 2026-11-27) the cart's yaw barely answers the hand's torque for the first 0.3-0.5 m after a change to reverse, while
        # the casters swing round; this puts extra scrub resistance into that phase. rosparam "/mujoco/caster_flip_scrub" = [k, m0_scale]:
        # in the per-hub law above each caster's M0 is multiplied by m0_scale * f_flip, f_flip = 1 + (k - 1) 0.5 (1 - cos_delta),
        # cos_delta = v_roll / sqrt(v_roll^2 + v_perp^2 + eps_f^2), eps_f 0.02 m/s, from the simulated caster's own state ("_caster_flip_cos":
        # v_roll the pivot's signed speed along the wheel's rolling direction, positive when the wheel trails): 1 for an aligned trailing
        # caster, k for one pointing exactly the wrong way. It multiplies together with the noisy scrub's factor, at every step (not only
        # after the first hold request: it is physics, not a disturbance). E.g. [3, 0.5]: the offline fit's law (M0 x 0.5, flip gain 3).
        # Not available with the cart-rate law ("caster_scrub_law" = 1: a warning there). Unset (default): None, nothing computed.
        # One-time debug lines: cos_delta etc. of each caster at the first active call and at the first call with a pivot faster than
        # 0.05 m/s (a cart rolling forward with trailing casters must show cos_delta near +1; near -1 there would mean an inverted sign).
        if not hasattr(self, '_cflip'):
            self._cflip = None
            try: p_ = rospy.get_param('/mujoco/caster_flip_scrub', None)
            except Exception: p_ = None
            if p_:
                try:
                    k, s0 = float(p_[0]), float(p_[1])
                    self._cflip = dict(k=k, s0=s0, v6=np.zeros(6), dbg=2)
                    rospy.loginfo("MuJoCo engine: caster flip scrub: M0 x %.3f x (1 + (%.3f - 1) 0.5 (1 - cos_delta)), eps_f 0.02 m/s, %d casters" % (s0, k, len(pairs)))
                except Exception as e_:
                    rospy.logwarn("MuJoCo engine: /mujoco/caster_flip_scrub not applied (%r)" % (e_,))
        C_ = self._cflip
        if C_ is None:
            return None
        k, s0, v6 = C_['k'], C_['s0'], C_['v6']; out = np.empty(len(pairs)); dbg = []
        for i_c, (hb, wb) in enumerate(pairs):
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_XBODY, hb, v6, 0)   # the hub's frame origin = the pivot; [ang; lin], world frame
            v_roll, v_perp, cd = self._caster_flip_cos(d.xpos[hb], d.xpos[wb], v6[3:5])
            out[i_c] = s0*(1.0 + (k - 1.0)*0.5*(1.0 - cd))
            dbg.append((v_roll, v_perp, cd, out[i_c]))
        if C_['dbg'] == 2 or (C_['dbg'] == 1 and max(np.hypot(q[0], q[1]) for q in dbg) > 0.05):
            rospy.loginfo("MuJoCo engine: caster flip scrub (%s, t %.3f s): " % ('first call' if C_['dbg'] == 2 else 'first call with a pivot > 0.05 m/s', float(d.time))
                          + "; ".join("caster %d v_roll %+.4f v_perp %+.4f cos_delta %+.3f factor %.3f" % ((i_c,) + q) for i_c, q in enumerate(dbg)))
            C_['dbg'] -= 1
        return out

    def _apply_cart_yaw_noise(self):
        # 2026-11-28 (user: "Find why the carts' control models' behavior differs so much from the actual plant" -> the MuJoCo
        # counterfactuals, "Step 1 can be done now"): optional RANDOM YAW TORQUE ON THE CART, in the plant only. On the robot (runs
        # 2026_11_27_1-4, rigid handle) the cart's yaw balance I0 w_dot + m dx (v w + h w^2) - h m v_dot leaves about 1.3 N m rms that no
        # modelled term explains (casters, friction, rolling resistance, handle friction, base-cart twist, floor slope), as large as the
        # hand's push torque; MuJoCo's cart has no such term. rosparam "/mujoco/cart_yaw_torque_noise" = [sigma (N m), tau_s, seed]: an
        # Ornstein-Uhlenbeck torque (mean 0, standard deviation sigma, correlation time tau_s) about the world vertical on "cart/base_link",
        # sampled on a 10 ms grid of simulated time from the controller's first hold request (as the noisy caster scrub), from numpy's
        # default_rng(seed): the SAME seed gives the SAME torque in every run. Not available with the cart-rate scrub law ("caster_scrub_law"
        # = 1 writes the same body's torque): a warning, nothing applied. Unset (default) or before the first hold request: no torque.
        if not hasattr(self, '_cynoise'):
            self._cynoise = None
            try: p_ = rospy.get_param('/mujoco/cart_yaw_torque_noise', None)
            except Exception: p_ = None
            if p_:
                sc = getattr(self, '_scrub', None)
                if sc is not None and sc[5] == 1:
                    rospy.logwarn("MuJoCo engine: /mujoco/cart_yaw_torque_noise ignored (the cart-rate scrub law uses the cart body's torque)")
                else:
                    try:
                        base = self.mj_model._model.body('cart/base_link').id
                        sig, tau, seed = float(p_[0]), float(p_[1]), int(p_[2]); dt = 0.01; a_ = float(np.exp(-dt / tau))
                        self._cynoise = dict(base=base, a=a_, b=sig*float(np.sqrt(1.0 - a_*a_)), dt=dt, rng=np.random.default_rng(seed),
                                             seq=[sig*float(np.random.default_rng(seed + 1000003).standard_normal())])
                        rospy.loginfo("MuJoCo engine: random cart yaw torque: sigma %.2f N m, correlation %.2f s, seed %d, from the first hold request" % (sig, tau, seed))
                    except Exception as e_:
                        rospy.logwarn("MuJoCo engine: /mujoco/cart_yaw_torque_noise not applied (%r)" % (e_,))
        # 2026-11-28: the cart's yaw torque xfrc_applied[cart base, 5] is written in ONE place, _cart_yaw_write (this noise + the caster
        # alignment law's counter torque, /mujoco/caster_align); with the alignment law unset it writes exactly what this function wrote.
        C_ = self._cynoise
        if C_ is None:
            self._cart_yaw_write(None)
            return
        d = self.mj_data._data; t = float(d.time); t0 = getattr(self, '_noise_t0_sim', None)
        if t0 is None or t < t0:
            self._cart_yaw_write(0.0)
            return
        k = int((t - t0) / C_['dt'])
        while len(C_['seq']) <= k:
            C_['seq'].append(C_['a']*C_['seq'][-1] + C_['b']*float(C_['rng'].standard_normal()))
        self._cart_yaw_write(C_['seq'][k])

    def _cart_yaw_write(self, tn):
        # 2026-11-28: the single writer of the cart's yaw torque about the world vertical, xfrc_applied[cart/base_link, 5]: tn = the random yaw
        # torque (_apply_cart_yaw_noise; None = that feature unset), ta = the caster alignment law's counter torque (_caster_align_torque;
        # None = unset), tr = the rear wheels' line-contact scrub (_rear_line_torque, /mujoco/wheel_line_contact; None = unset).
        # All None: nothing written (as before); tr None: exactly the code before (only tn: tn; only ta: ta; both: tn + ta); with tr: the
        # sum of the set ones (tn + tr, ta + tr, tn + ta + tr) or tr alone.
        # Called once per physics step from _apply_cart_yaw_noise (whichever feature is set), so the order of the sources does not matter.
        ta = self._caster_align_torque()
        tr = self._rear_line_torque()
        if tr is None:
            if ta is None:
                if tn is not None:
                    self.mj_data._data.xfrc_applied[self._cynoise['base'], 5] = tn
                return
            self.mj_data._data.xfrc_applied[self._calign['base'], 5] = ta if tn is None else tn + ta
            return
        tot = tr
        if tn is not None: tot = tot + tn
        if ta is not None: tot = tot + ta
        self.mj_data._data.xfrc_applied[self._lcontact['base'], 5] = tot

    @staticmethod
    def _align_z_step(z, v, dt, s0):
        # 2026-11-28: one explicit-Euler step of the casters' collective alignment z (caster_model_V3: dz/dt = (v - |v| z) / s0, |v| smooth:
        # sqrt(v^2 + 1e-6)); z -> +1 rolling forward, -1 reversing, lagging a change of direction by the length s0.
        return z + dt*(v - np.sqrt(v*v + 1e-6)*z)/s0

    @staticmethod
    def _align_rho(z, v, A_rev, A_fwd, c0, rho_min=0.05, v0=0.03):
        # 2026-11-28: (mu, rho) of the alignment law (caster_model_V3.rho_np with x = 1 - z): mu = 0.5 (1 - z tanh(v / v0)),
        # A = A_fwd + (A_rev - A_fwd) 0.5 (1 - tanh(v / v0)), rho = max_smooth(rho_min, 1 - c0 - A mu) (smoothing 1e-4).
        th = np.tanh(v/v0); mu = 0.5*(1.0 - z*th); A = A_fwd + (A_rev - A_fwd)*0.5*(1.0 - th); y = 1.0 - c0 - A*mu
        return mu, 0.5*(y + rho_min + np.sqrt((y - rho_min)**2 + 1e-4))

    def _caster_align_cfg(self):
        # 2026-11-28 (user: "'The flip still lasts as long as the caster trail kinematics say; making it longer needs a separate change.' -
        # explore options and try them."): optional CASTER ALIGNMENT LAW in the plant (the MPC's own variant: cart_mpc_V32_3_23 /
        # caster_model_V3, set entry mpc_caster_law 'align'). rosparam "/mujoco/caster_align" = [A_rev, A_fwd, c0, s0, m0_scale], read once
        # here (None when unset or unusable). Robot runs 2026-11-27: right after a change to reverse the cart's yaw barely answers the hand's
        # torque for about 0.5 m rolled; the law: one state z of the casters' collective alignment, integrated with the physics step from the
        # cart's forward speed v (dz/dt = (v - |v| z) / s0, from z = +1 at the start of the simulation), and the hand's yaw torque on the cart
        # attenuated to rho tau_hand: a counter torque -(1 - rho) tau_hand about the world vertical on "cart/base_link" (_caster_align_torque),
        # rho = max_smooth(0.05, 1 - c0 - A(v) mu), mu = 0.5 (1 - z tanh(v / 0.03)). While active, the per-hub scrub's M0 is multiplied by
        # m0_scale (the law replaces most of the scrub), composing with the noisy scrub's and the flip scrub's factors.
        # Not available with the cart-rate scrub law ("caster_scrub_law" = 1 writes the cart body's torque): a warning, None.
        if hasattr(self, '_calign'):
            return self._calign
        self._calign = None
        try: p_ = rospy.get_param('/mujoco/caster_align', None)
        except Exception: p_ = None
        if not p_:
            return None
        sc = getattr(self, '_scrub', None)
        if sc is not None and sc[5] == 1:
            rospy.logwarn("MuJoCo engine: /mujoco/caster_align ignored (the cart-rate scrub law uses the cart body's torque)")
            return None
        try:
            A_rev, A_fwd, c0, s0, m0s = [float(q) for q in p_]
            if not s0 > 0: raise ValueError('s0 must be > 0')
            m = self.mj_model._model; base = m.body('cart/base_link').id
            # the geoms of the robot's tool (names "tool/...", the tool holder's prongs and plate) and of the cart (every body in the subtree of
            # "cart/base_link": handle, poles, bed, casters, wheels)
            in_cart = np.zeros(m.nbody, dtype=bool)
            for b in range(m.nbody):
                c = b
                while c > 0 and c != base: c = int(m.body_parentid[c])
                in_cart[b] = (c == base)
            g_cart = in_cart[np.asarray(m.geom_bodyid, dtype=int)]
            g_tool = np.array([(m.geom(i).name or '').startswith('tool/') for i in range(m.ngeom)], dtype=bool)
            if not g_tool.any(): raise ValueError('no "tool/..." geoms in the model')
            self._calign = dict(A_rev=A_rev, A_fwd=A_fwd, c0=c0, s0=s0, m0_scale=m0s, base=base, g_cart=g_cart, g_tool=g_tool,
                                z=1.0, tau_f=0.0, tc=0.02, dt=float(m.opt.timestep), v6=np.zeros(6), f6=np.zeros(6), dbg=True)
            rospy.loginfo("MuJoCo engine: caster alignment law: A_rev %.3f, A_fwd %.3f, c0 %.3f, s0 %.3f m, v0 0.03 m/s, rho_min 0.05; scrub M0 x %.3f;"
                          " hand torque from %d tool geoms on %d cart geoms, low-pass 0.02 s" % (A_rev, A_fwd, c0, s0, m0s, int(g_tool.sum()), int(g_cart.sum())))
        except Exception as e_:
            self._calign = None
            rospy.logwarn("MuJoCo engine: /mujoco/caster_align not applied (%r)" % (e_,))
        return self._calign

    def _caster_align_tau_hand(self, m, d, C_):
        # 2026-11-28: the hand's yaw torque on the cart, tau_hand (N m, about the world vertical through the rear-axle mid-point = the frame
        # origin of "cart/base_link"; its fixed rear wheels' hubs are at model x = 0), from the contact forces between the robot's tool geoms
        # and any cart geom (as _log_yaw_forces sums the tool-handle contacts: mj_contactForce in the contact frame, rotated to the world: the
        # force of geom1 on geom2; the force ON THE CART is that or its negative). These are the contacts of the PREVIOUS physics step (d.contact
        # after mj_step holds the forces solved at that step's start state), so the counter torque lags the hand by one step (1 ms).
        ncon = int(d.ncon)
        if ncon == 0:
            return 0.0
        g1 = np.asarray(d.contact.geom1[:ncon], dtype=int); g2 = np.asarray(d.contact.geom2[:ncon], dtype=int)
        gt, gc = C_['g_tool'], C_['g_cart']
        sel = np.flatnonzero((gt[g1] & gc[g2]) | (gc[g1] & gt[g2]))
        if sel.size == 0:
            return 0.0
        p0 = d.xpos[C_['base']]; tau = 0.0; f6 = C_['f6']
        for i in sel:
            con = d.contact[int(i)]
            mujoco.mj_contactForce(m, d, int(i), f6)
            Fw = con.frame.reshape(3, 3).T @ f6[0:3]          # force of geom1 on geom2 (world)
            F = Fw if gc[g2[i]] else -Fw                       # the force on the cart
            r = con.pos - p0
            tau += float(r[0]*F[1] - r[1]*F[0])
        return tau

    def _caster_align_torque(self):
        # 2026-11-28: the alignment law's counter torque for this physics step (None when /mujoco/caster_align is unset). Every step: the cart's
        # forward speed v = the velocity of the rear-axle mid-point ("cart/base_link" frame origin, mj_objectVelocity XBODY, world frame) along
        # the cart's forward axis. The forward axis is the cart MODEL's -x: the casters sit at model x -0.91, the handle at +0.255, and the
        # playground (V18) places the cart at euler 0 0 pi, the nodes take the MPC's cart yaw as the model's yaw + pi (bhand_dem_pose_V24_78).
        # rho from z and v (below), then z advanced by one Euler step dt = the physics time step; tau_hand (_caster_align_tau_hand, the
        # previous step's contacts) low-passed with a time constant of 0.02 s, because contact forces of the prongs on the handle are
        # impulsive by nature (contacts opening and closing at 1 kHz); returned -(1 - rho) tau_hand_filtered. One-time debug line at the first
        # step with |v| > 0.05 m/s: v, z, mu, rho, tau_hand (raw and filtered), the forward axis (a cart pushed forward must show v > 0, z -> +1).
        C_ = self._caster_align_cfg()
        if C_ is None:
            return None
        m = self.mj_model._model; d = self.mj_data._data; base = C_['base']; v6 = C_['v6']
        v, _w, fx, fy, n = self._cart_planar_motion(m, d, base, v6)   # 2026-11-28: moved into a helper (same operations), shared with _rear_line_torque
        z = C_['z']
        mu, rho = self._align_rho(z, v, C_['A_rev'], C_['A_fwd'], C_['c0'])
        C_['z'] = self._align_z_step(z, v, C_['dt'], C_['s0'])
        tau_raw = self._caster_align_tau_hand(m, d, C_)
        C_['tau_f'] += (C_['dt']/(C_['tc'] + C_['dt']))*(tau_raw - C_['tau_f'])
        if C_['dbg'] and abs(v) > 0.05:
            C_['dbg'] = False
            rospy.loginfo("MuJoCo engine: caster alignment law (first step with |v| > 0.05 m/s, t %.3f s): v %+.4f m/s, z %+.4f, mu %.4f, rho %.4f,"
                          " tau_hand %+.4f N m (raw %+.4f), forward axis (%+.3f, %+.3f), counter torque %+.4f N m"
                          % (float(d.time), v, z, mu, rho, C_['tau_f'], tau_raw, fx/n, fy/n, -(1.0 - rho)*C_['tau_f']))
        return float(-(1.0 - rho)*C_['tau_f'])

    @staticmethod
    def _cart_planar_motion(m, d, base, v6):
        # 2026-11-28: (v, w, fx, fy, n) of the cart: v its forward speed = the velocity of the rear-axle mid-point ("cart/base_link" frame
        # origin, mj_objectVelocity XBODY, world frame) along the cart's forward axis, w its yaw rate (world z), (fx, fy) the forward axis
        # (not normalised; n its length). The forward axis is the cart MODEL's -x (see _caster_align_torque). Moved here from
        # _caster_align_torque (the same operations), so the alignment law and the rear wheels' line contact share one sign logic.
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_XBODY, base, v6, 0)   # [ang; lin], world frame, at the body frame origin
        R = d.xmat[base].reshape(3, 3); fx, fy = -R[0, 0], -R[1, 0]; n = np.hypot(fx, fy)
        v = float((v6[3]*fx + v6[4]*fy)/n) if n > 1e-9 else 0.0
        return v, float(v6[2]), fx, fy, n

    @staticmethod
    def _line_static_factor(rate, r_s, w_s=0.05):
        # 2026-11-28: the line contact's static friction factor 1 + (r_s - 1) exp(-(rate / w_s)^2): r_s (static over kinetic) at rate 0,
        # -> 1 for |rate| >> w_s (rad/s).
        return 1.0 + (r_s - 1.0)*np.exp(-(rate/w_s)**2)

    @staticmethod
    def _rear_line_torques(v, w, ys, M_r, a, eps):
        # 2026-11-28: the rear wheels' scrub torques on the cart about the vertical, one per wheel at the lateral offset y (cart frame, left
        # positive): heading rate w, rolling speed v - w y, tau = -M_r w a / sqrt((w a)^2 + (v - w y)^2 + eps^2) (caster_model_V4.rear_scrub_np).
        return np.array([-M_r*w*a/np.sqrt((w*a)**2 + (v - w*y)**2 + eps**2) for y in ys])

    @staticmethod
    def _ou_make(sigma, tau, seed, n, dt=0.01):
        # 2026-11-28: an Ornstein-Uhlenbeck process of n independent channels (mean 0, standard deviation sigma, correlation time tau) on a grid
        # of dt, from numpy's default_rng(seed) (the start value from the stationary law, default_rng(seed + 1000003)), as _scrub_noise_factors.
        a_ = float(np.exp(-dt/tau))
        return dict(a=a_, b=sigma*float(np.sqrt(1.0 - a_*a_)), dt=dt, rng=np.random.default_rng(seed),
                    seq=[sigma*np.random.default_rng(seed + 1000003).standard_normal(n)])

    @staticmethod
    def _ou_at(S, k):
        # 2026-11-28: the k-th sample (k >= 0) of an _ou_make process (the sequence extended as needed; the same seed: the same sequence).
        n = len(S['seq'][0])
        while len(S['seq']) <= k:
            S['seq'].append(S['a']*S['seq'][-1] + S['b']*S['rng'].standard_normal(n))
        return S['seq'][k]

    def _line_contact_cfg(self):
        # 2026-11-28 (user: "the actual wheels (front and rear) are cylinders having a line contact and not 2D discs having a point contact";
        # tread width of the rear wheels and of the casters 1 inch, hard rubber): optional WHEEL LINE CONTACT in the plant (the MPC's own
        # variant: cart_mpc_V32_3_24 / caster_model_V4, set entries mpc_rear_scrub_M and mpc_scrub_M0). A tread of width b under the load N
        # with friction mu resists a change of heading with M = mu N b / 4 (mu 0.51, b 0.0254 m: rear wheels 0.205 N m each, casters 0.19 N m
        # each). The simulated wheels are ellipsoids (point contact, no torsional friction): the only scrub was the engine's torque on the
        # caster hubs (_apply_caster_scrub), none on the rear wheels. rosparam "/mujoco/wheel_line_contact" = [M_rear, M_caster, r_s, sigma_h,
        # seed] (optionally + [a_rear, eps_rear], default 0.04 m, 0.03 m/s), read once here (None when unset or unusable):
        #   L1 REAR-WHEEL SCRUB: a yaw torque on "cart/base_link" (through _cart_yaw_write, ADDED to the random yaw torque and the alignment
        #      law's torque), per rear wheel ("cart/whl/RL_link", "cart/whl/RR_link", at the lateral offset y_i from the rear-axle mid-point,
        #      taken from the bodies' positions at every step): tau_i = -M_rear f_s(w) w a / sqrt((w a)^2 + (v - w y_i)^2 + eps^2), w the cart's
        #      yaw rate, v its forward speed (_cart_planar_motion), a, eps = a_rear, eps_rear (the MPC's mpc_scrub_a, mpc_scrub_eps: 0.04,
        #      0.03; NOTE the model's caster_scrub_eps of the per-hub law is 0.001).
        #   L2 CASTER SCRUB SIZE: in the per-hub law the model's caster_scrub_M0 is replaced by M_caster (per caster); the noisy scrub's, the
        #      flip scrub's and the alignment law's factors still multiply it.
        #   L3 STATIC FRICTION: the per-hub scrub x f_s(phi_dot), the rear wheels' x f_s(w): f_s = 1 + (r_s - 1) exp(-(rate / 0.05)^2)
        #      (_line_static_factor; r_s = static over kinetic, e.g. 1.3).
        #   L4 UNPREDICTABLE FLIP DIRECTION: real casters, after a reversal, swing round in a direction set by small misalignments; the simulated
        #      ones start exactly aligned and flip the way the kinematics dictate. A small independent Ornstein-Uhlenbeck torque on each caster
        #      hub about the vertical (standard deviation sigma_h N m, correlation time 0.3 s, default_rng(seed), on a 10 ms grid of simulated
        #      time from the start of the simulation = the first physics step), added to the hub's scrub torque.
        # L2-L4 need the per-hub scrub law (the model's caster_scrub_* numerics); without it only L1 is applied (logged). Not available with the
        # cart-rate scrub law ("caster_scrub_law" = 1 writes the cart body's torque): a warning, None. Unset (default): None, nothing computed.
        # One-time debug line at the first step with |w| > 0.05 rad/s: v, w, the rear wheels' rolling speeds and torques, the hubs' noise.
        if hasattr(self, '_lcontact'):
            return self._lcontact
        self._lcontact = None
        try: p_ = rospy.get_param('/mujoco/wheel_line_contact', None)
        except Exception: p_ = None
        if not p_:
            return None
        sc = getattr(self, '_scrub', None)
        if sc is not None and sc[5] == 1:
            rospy.logwarn("MuJoCo engine: /mujoco/wheel_line_contact ignored (the cart-rate scrub law uses the cart body's torque)")
            return None
        try:
            q = [float(x) for x in p_]
            if len(q) not in (5, 7): raise ValueError('expected [M_rear, M_caster, r_s, sigma_h, seed] (+ [a_rear, eps_rear]), got %d numbers' % len(q))
            M_r, M_c, r_s, sig_h, seed = q[0], q[1], q[2], q[3], int(round(q[4]))
            a_r, eps_r = (q[5], q[6]) if len(q) == 7 else (0.04, 0.03)
            if not (M_r >= 0 and M_c >= 0 and r_s > 0 and sig_h >= 0 and a_r > 0 and eps_r > 0): raise ValueError('M_rear, M_caster, sigma_h >= 0; r_s, a, eps > 0 (%r)' % (q,))
            m = self.mj_model._model; base = m.body('cart/base_link').id
            wheels = [m.body('cart/whl/RL_link').id, m.body('cart/whl/RR_link').id]
            n_h = len(sc[3]) if sc is not None else 0
            self._lcontact = dict(M_rear=M_r, M_caster=M_c, r_s=r_s, w_s=0.05, sigma_h=sig_h, seed=seed, a=a_r, eps=eps_r, base=base,
                                  wheels=wheels, hubs=n_h > 0, hn=self._ou_make(sig_h, 0.3, seed, max(n_h, 1)), hn_t0=None,
                                  hn_last=None, v6=np.zeros(6), dbg=True)
            rospy.loginfo("MuJoCo engine: wheel line contact: rear wheels M %.3f N m each (a %.3f m, eps %.3f m/s); %s; static factor r_s %.2f"
                          " (w_s 0.05 rad/s); hub noise sigma %.3f N m, correlation 0.30 s, seed %d"
                          % (M_r, a_r, eps_r, ('casters M0 %.3f N m each (replaces the model value %.3f) on %d hubs' % (M_c, sc[0], n_h)) if n_h > 0
                             else 'NO per-hub caster scrub in the model: M_caster, the casters static factor and the hub noise not applied', r_s, sig_h, seed))
        except Exception as e_:
            self._lcontact = None
            rospy.logwarn("MuJoCo engine: /mujoco/wheel_line_contact not applied (%r)" % (e_,))
        return self._lcontact

    def _line_hub_noise(self, C_, t):
        # 2026-11-28: the caster hubs' random torques (N m, one per hub) at the simulated time t (L4 of _line_contact_cfg): the OU sample of the
        # 10 ms grid cell of t, counted from the first call (the first physics step). Stored for the debug line.
        if C_['hn_t0'] is None:
            C_['hn_t0'] = t
        k = max(0, int((t - C_['hn_t0'])/C_['hn']['dt']))
        C_['hn_last'] = self._ou_at(C_['hn'], k)
        return C_['hn_last']

    def _rear_line_torque(self):
        # 2026-11-28: the rear wheels' line-contact scrub torque on the cart for this physics step (L1 of _line_contact_cfg; None when unset):
        # the sum over "cart/whl/RL_link", "cart/whl/RR_link" of -M_rear f_s(w) w a / sqrt((w a)^2 + (v - w y_i)^2 + eps^2), y_i the wheel
        # centre's offset from the rear-axle mid-point along the cart's left axis (the forward axis rotated by +90 deg about the vertical).
        C_ = self._line_contact_cfg()
        if C_ is None:
            return None
        m = self.mj_model._model; d = self.mj_data._data; base = C_['base']
        v, w, fx, fy, n = self._cart_planar_motion(m, d, base, C_['v6'])
        if n > 1e-9:
            lx, ly = -fy/n, fx/n
            p0 = d.xpos[base]; ys = [float((d.xpos[b][0] - p0[0])*lx + (d.xpos[b][1] - p0[1])*ly) for b in C_['wheels']]
        else:
            ys = [0.0, 0.0]
        fs = self._line_static_factor(w, C_['r_s'], C_['w_s'])
        tq = fs*self._rear_line_torques(v, w, ys, C_['M_rear'], C_['a'], C_['eps'])
        if C_['dbg'] and abs(w) > 0.05:
            C_['dbg'] = False
            hn = C_['hn_last']
            rospy.loginfo("MuJoCo engine: wheel line contact (first step with |w| > 0.05 rad/s, t %.3f s): v %+.4f m/s, w %+.4f rad/s; rear wheels"
                          " y %+.4f / %+.4f m, rolling %+.4f / %+.4f m/s, torques %+.5f / %+.5f N m (static factor %.4f); hub noise %s N m"
                          % (float(d.time), v, w, ys[0], ys[1], v - w*ys[0], v - w*ys[1], tq[0], tq[1], fs,
                             'none' if hn is None or not C_['hubs'] else ' / '.join('%+.5f' % x for x in hn)))
        return float(tq.sum())

    def _scrub_noise_factors(self, t, n):
        # 2026-11-24 (user: "Can we vary the sliding coefficient to encourage flipping the casters noisily? That might show which
        # stretch-strategy is robust." -> "Prioritize these trials"): optional NOISY CASTER SCRUB, in the plant only (the MPC's model keeps the
        # constant M0). rosparam "/mujoco/caster_scrub_noise" = [sigma, tau_s, seed]: each caster's scrub M0 is multiplied by
        # f_i(t) = max(0, 1 + n_i(t)), n_i an Ornstein-Uhlenbeck process (mean 0, standard deviation sigma, correlation time tau_s), independent
        # per caster, sampled on a 10 ms grid of simulated time from the controller's first hold request (= its first MPC call, as the base
        # stalls), drawn from numpy's default_rng(seed): the SAME seed gives the SAME disturbance in every run, whatever the controller does.
        # E.g. [0.5, 0.3, 1]: M0 varies by about +-50 % (clipped at 0), changing over about 0.3 s; a caster with f near 0 swivels freely, one
        # with f near 2 sticks, so the casters stick and flip unevenly. Unset (default) or before the first hold request: f = 1 (as before).
        if not hasattr(self, '_snoise'):
            self._snoise = None
            p_ = rospy.get_param('/mujoco/caster_scrub_noise', None)
            if p_:
                sig, tau, seed = float(p_[0]), float(p_[1]), int(p_[2]); dt = 0.01; a_ = float(np.exp(-dt / tau))
                self._snoise = dict(sig=sig, a=a_, b=sig*float(np.sqrt(1.0 - a_*a_)), dt=dt, rng=np.random.default_rng(seed),
                                    seq=[sig*np.random.default_rng(seed + 1000003).standard_normal(n)])   # n(0) from the stationary law
                rospy.loginfo("MuJoCo engine: noisy caster scrub: M0 x max(0, 1 + n(t)), sigma %.2f, correlation %.2f s, seed %d, %d casters, from the first hold request"
                              % (sig, tau, seed, n))
        S_ = self._snoise; t0 = getattr(self, '_noise_t0_sim', None)
        if S_ is None or t0 is None or t < t0:
            return np.ones(n)
        k = int((t - t0) / S_['dt'])
        while len(S_['seq']) <= k:
            S_['seq'].append(S_['a']*S_['seq'][-1] + S_['b']*S_['rng'].standard_normal(n))
        return np.maximum(0.0, 1.0 + S_['seq'][k])

    def _log_yaw_forces(self):
        # 2026-11-18 (user: "do it" = find what loads the base's yaw; "confirm that the prongs are free to rotate about its yaw-axis"): optional
        # log, OFF unless the environment variable MJ_YAW_FORCE_LOG names a CSV file. Every 10 physics steps (10 ms) one row:
        #   base yaw joint "smt/orie/z": rate, and its generalized force by source (N m): actuator, passive (damping), constraint (all
        #   constraint rows: contacts, joint friction, limits, equalities), bias (Coriolis, gravity), inertial (M qacc, all joints' coupling);
        #   the contacts' share split by what the robot touches OUTSIDE the yaw joint's subtree: torque about the yaw axis (through the joint's
        #   anchor) of the contact force on the robot side, for wheel-ground, tool-handle (geom names "tool/...") and any other pair;
        #   tool holder joint "wam/tool/holder_yaw": angle, rate, passive torque (spring + damping) and constraint torque (its frictionloss and
        #   any contact rows): what the free joint can transmit.
        # The names of the "other" contact pairs go to <file>.other.txt. The simulation is not changed (read-only).
        if not hasattr(self, '_yawlog'):
            self._yawlog = None
            path = os.environ.get('MJ_YAW_FORCE_LOG', '')
            if not path:
                return
            m = self.mj_model._model
            jz = m.joint('smt/orie/z').id; jh = m.joint('wam/tool/holder_yaw').id
            dz, dh = int(m.jnt_dofadr[jz]), int(m.jnt_dofadr[jh])
            bz = int(m.jnt_bodyid[jz]); sub = np.zeros(m.nbody, dtype=bool)
            for b in range(m.nbody):
                c = b
                while c > 0 and c != bz: c = int(m.body_parentid[c])
                sub[b] = (c == bz)
            f = open(path, 'w')
            f.write('t,yaw_rate,act,passive,constraint,bias,inertial,contact_wheels,contact_tool,contact_other,holder_q,holder_qd,holder_passive,holder_constraint\n')
            self._yawlog = dict(f=f, path=path, jz=jz, dz=dz, dh=dh, qh=int(m.jnt_qposadr[jh]), sub=sub, n=0, other={}, f6=np.zeros(6), mq=np.zeros(m.nv))
            rospy.loginfo("MuJoCo engine: base yaw force log -> %s" % path)
        L = self._yawlog
        if L is None:
            return
        L['n'] += 1
        if L['n'] % 10:
            return
        m = self.mj_model._model; d = self.mj_data._data; dz, dh = L['dz'], L['dh']
        anchor = d.xanchor[L['jz']]; axis = d.xaxis[L['jz']]
        tw = tt = to = 0.0
        for i in range(d.ncon):
            con = d.contact[i]
            b1, b2 = int(m.geom_bodyid[con.geom1]), int(m.geom_bodyid[con.geom2])
            s1, s2 = L['sub'][b1], L['sub'][b2]
            if s1 == s2:
                continue
            mujoco.mj_contactForce(m, d, i, L['f6'])
            Fw = con.frame.reshape(3, 3).T @ L['f6'][0:3]        # force of geom1 on geom2 (world), along the normal geom1 -> geom2
            F_robot = Fw if s2 else -Fw
            tz = float(np.dot(np.cross(con.pos-anchor, F_robot), axis))
            n1, n2 = m.geom(con.geom1).name, m.geom(con.geom2).name
            if 'whl' in n1 or 'whl' in n2: tw += tz
            elif n1.startswith('tool/') or n2.startswith('tool/'): tt += tz
            else:
                to += tz; key = n1+' | '+n2; L['other'][key] = L['other'].get(key, 0.0)+tz
        mujoco.mj_mulM(m, d, L['mq'], d.qacc)
        L['f'].write('%.4f,%.5f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f\n' % (
            d.time, d.qvel[dz], d.qfrc_actuator[dz], d.qfrc_passive[dz], d.qfrc_constraint[dz], d.qfrc_bias[dz], L['mq'][dz], tw, tt, to,
            d.qpos[L['qh']], d.qvel[dh], d.qfrc_passive[dh], d.qfrc_constraint[dh]))
        if L['n'] % 10000 == 0:
            L['f'].flush()
            with open(L['path']+'.other.txt', 'w') as g:
                for k, v in sorted(L['other'].items(), key=lambda kv: -abs(kv[1])): g.write('%+.3f  %s\n' % (v*0.01, k))

    def _hold_callback(self, msg):
        # "/mujoco/hold" (std_msgs/Bool): True = pause the simulation, False = resume
        if msg.data and not self._hold:
            self._hold_since_wall = _wall_time.time()
            self._hold_timed_out = False
            self._hold_req_sim = float(self.mj_data.time)   # 2026-11-23: the acknowledgement's request time (simulated)
            # 2026-11-24: the first hold request (= the controller's first MPC call) is t = 0 of the simulated base stalls
            # (/mujoco/base_stall_intervals, control_commands.vel_PID)
            _cc = getattr(self, 'summit_control_commands', None)
            if _cc is not None and getattr(_cc, 'stall_t0', None) is None:
                _cc.stall_t0 = rospy.Time().now().to_time()
            if getattr(self, '_noise_t0_sim', None) is None:   # 2026-11-24: t = 0 of the noisy caster scrub (/mujoco/caster_scrub_noise)
                self._noise_t0_sim = float(self.mj_data.time)
        self._hold = bool(msg.data)

    def _hold_active(self):
        # True while a hold is requested and has not exceeded "/mujoco/max_hold_wall_time" (wall time)
        if not self._hold:
            return False
        if (_wall_time.time()-self._hold_since_wall) > self._max_hold_wall_time:
            if not self._hold_timed_out:
                rospy.logwarn("MuJoCo engine: hold requested on /mujoco/hold for more than %.1f s (wall time): released" % self._max_hold_wall_time)
                self._hold_timed_out = True
            return False
        return True

    def _update(self):

        # 2026-11-14: while a hold is active, neither step the physics nor run the controllers that integrate over time (base
        # velocity PID: its time-step would be ~0 with the clock paused); keep the GUI responsive and keep publishing "/clock".
        if self._hold_active():
            if self._hold_req_sim is not None:   # 2026-11-23: the first update with the hold in effect -> acknowledge it once
                self._hold_n += 1
                _row = [float(self._hold_n), self._hold_req_sim, float(self.mj_data.time)]
                self._hold_req_sim = None
                self._hold_ack_pub.publish(Float64MultiArray(data=_row))
                if self._hold_ack_log:
                    try:
                        with open(self._hold_ack_log, 'a') as _f: _f.write('%d,%.4f,%.4f\n' % tuple(_row))
                    except Exception:
                        pass
            self.mj_viewer.process_safe()
            sim_time_msg = Clock()
            sim_time_msg.clock = rospy.Time.from_sec(self.mj_data.time)
            self.clock_pub.publish(sim_time_msg)
            _wall_time.sleep(0.001)
            return

        # Get current velocity of base for PID control
        # For Summit
        if (self._robot_list[0]):
            # self.summit_currentx_vel = self.mj_data.body(self.summit_base_name+"/base_link").cvel[3]
            # self.summit_currenty_vel = self.mj_data.body(self.summit_base_name+"/base_link").cvel[4]
            # self.summit_currenttheta_vel = self.mj_data.body(self.summit_base_name+"/base_link").cvel[2]
            # https://www.roboti.us/forum/index.php?threads/reading-sensor-values.3972/#post-5368
            mb_velocimeter_id = self.mj_model.name2id("velocimeter_mb",'sensor')
            mb_gyroscope_id = self.mj_model.name2id("gyroscope_mb",'sensor')
            mb_quaternion_id = self.mj_model.name2id("global_quat_mb",'sensor')
            mb_whl_lf_id = self.mj_model.name2id("joint_vel_mb_lf",'sensor')
            mb_whl_rf_id = self.mj_model.name2id("joint_vel_mb_rf",'sensor')
            mb_whl_rr_id = self.mj_model.name2id("joint_vel_mb_rr",'sensor')
            mb_whl_lr_id = self.mj_model.name2id("joint_vel_mb_lr",'sensor')
            # Sensor index
            mb_velocimeter_sensor_index = self.mj_model.sensor_adr[mb_velocimeter_id]
            mb_gyroscope_sensor_index = self.mj_model.sensor_adr[mb_gyroscope_id]
            mb_quaternion_sensor_index = self.mj_model.sensor_adr[mb_quaternion_id]
            mb_whl_lf_sensor_index = self.mj_model.sensor_adr[mb_whl_lf_id]
            mb_whl_rf_sensor_index = self.mj_model.sensor_adr[mb_whl_rf_id]
            mb_whl_rr_sensor_index = self.mj_model.sensor_adr[mb_whl_rr_id]
            mb_whl_lr_sensor_index = self.mj_model.sensor_adr[mb_whl_lr_id]
            # Sensor dimension
            mb_velocimeter_sensor_dim = self.mj_model.sensor_dim[mb_velocimeter_id]
            mb_gyroscope_sensor_dim = self.mj_model.sensor_dim[mb_gyroscope_id]
            mb_quaternion_sensor_dim = self.mj_model.sensor_dim[mb_quaternion_id]
            mb_whl_lf_sensor_dim = self.mj_model.sensor_dim[mb_whl_lf_id]
            mb_whl_rf_sensor_dim = self.mj_model.sensor_dim[mb_whl_rf_id]
            mb_whl_rr_sensor_dim = self.mj_model.sensor_dim[mb_whl_rr_id]
            mb_whl_lr_sensor_dim = self.mj_model.sensor_dim[mb_whl_lr_id]
            # Append sensor data
            mb_velocimeter_sensor_data = self.mj_data.sensordata[mb_velocimeter_sensor_index:(mb_velocimeter_sensor_index+mb_velocimeter_sensor_dim)]
            mb_gyroscope_sensor_data = self.mj_data.sensordata[mb_gyroscope_sensor_index:(mb_gyroscope_sensor_index+mb_gyroscope_sensor_dim)]
            mb_quaternion_sensor_data = self.mj_data.sensordata[mb_quaternion_sensor_index:(mb_quaternion_sensor_index+mb_quaternion_sensor_dim)]
            mb_whl_lf_sensor_data = self.mj_data.sensordata[mb_whl_lf_sensor_index:(mb_whl_lf_sensor_index+mb_whl_lf_sensor_dim)]
            mb_whl_rf_sensor_data = self.mj_data.sensordata[mb_whl_rf_sensor_index:(mb_whl_rf_sensor_index+mb_whl_rf_sensor_dim)]
            mb_whl_rr_sensor_data = self.mj_data.sensordata[mb_whl_rr_sensor_index:(mb_whl_rr_sensor_index+mb_whl_rr_sensor_dim)]
            mb_whl_lr_sensor_data = self.mj_data.sensordata[mb_whl_lr_sensor_index:(mb_whl_lr_sensor_index+mb_whl_lr_sensor_dim)]

            self.summit_currentx_vel = mb_velocimeter_sensor_data[0]
            self.summit_currenty_vel = mb_velocimeter_sensor_data[1]
            self.summit_currenttheta_vel = mb_gyroscope_sensor_data[2]
            self.summit_current_whl_vel[0,0] = mb_whl_lf_sensor_data
            self.summit_current_whl_vel[1,0] = mb_whl_rf_sensor_data
            self.summit_current_whl_vel[2,0] = mb_whl_rr_sensor_data
            self.summit_current_whl_vel[3,0] = mb_whl_lr_sensor_data

            try:
                quaternion_vec = R.from_quat(np.array([mb_quaternion_sensor_data[1],
                                                       mb_quaternion_sensor_data[2],
                                                       mb_quaternion_sensor_data[3],
                                                       mb_quaternion_sensor_data[0]]))
                rot_mat = quaternion_vec.as_matrix()
                self.summit_current_theta = np.arctan2(rot_mat[1,0],rot_mat[0,0])
            except:
                # The initial query gives an incorrect quaternion (the norm of the quaternion-output is not ==1), so we try to catch it and throw out a deafult 0-value.
                self.summit_current_theta = 0

        # For Fetch
        if (self._robot_list[1]):
            # Place sensors on the Fetch. DO NOT USE cvel. (https://github.com/google-deepmind/mujoco/issues/2210#issuecomment-2476113820)
            fetch_velocimeter_id = self.mj_model.name2id("velocimeter_fetch",'sensor')
            fetch_gyroscope_id = self.mj_model.name2id("gyroscope_fetch",'sensor')
            fetch_quaternion_id = self.mj_model.name2id("global_quat_fetch",'sensor')
            # Sensor index
            fetch_velocimeter_sensor_index = self.mj_model.sensor_adr[fetch_velocimeter_id]
            fetch_gyroscope_sensor_index = self.mj_model.sensor_adr[fetch_gyroscope_id]
            fetch_quaternion_sensor_index = self.mj_model.sensor_adr[fetch_quaternion_id]
            # Sensor dimension
            fetch_velocimeter_sensor_dim = self.mj_model.sensor_dim[fetch_velocimeter_id]
            fetch_gyroscope_sensor_dim = self.mj_model.sensor_dim[fetch_gyroscope_id]
            fetch_quaternion_sensor_dim = self.mj_model.sensor_dim[fetch_quaternion_id]
            # Append sensor data
            fetch_velocimeter_sensor_data = self.mj_data.sensordata[fetch_velocimeter_sensor_index:(fetch_velocimeter_sensor_index+fetch_velocimeter_sensor_dim)]
            fetch_gyroscope_sensor_data = self.mj_data.sensordata[fetch_gyroscope_sensor_index:(fetch_gyroscope_sensor_index+fetch_gyroscope_sensor_dim)]
            fetch_quaternion_sensor_data = self.mj_data.sensordata[fetch_quaternion_sensor_index:(fetch_quaternion_sensor_index+fetch_quaternion_sensor_dim)]
            self.fetch_currentx_vel = fetch_velocimeter_sensor_data[0]
            self.fetch_currenty_vel = fetch_velocimeter_sensor_data[1]
            self.fetch_currenttheta_vel = fetch_gyroscope_sensor_data[2]

            try:
                quaternion_vec = R.from_quat(np.array([fetch_quaternion_sensor_data[1],
                                                       fetch_quaternion_sensor_data[2],
                                                       fetch_quaternion_sensor_data[3],
                                                       fetch_quaternion_sensor_data[0]]))
                rot_mat = quaternion_vec.as_matrix()
                self.fetch_current_theta = np.arctan2(rot_mat[1,0],rot_mat[0,0])
            except:
                # The initial query gives an incorrect quaternion (the norm of the quaternion-output is not ==1), so we try to catch it and throw out a deafult 0-value.
                self.fetch_current_theta = 0
        
        # For Forklift
        if (self._robot_list[2]):
            # Place sensors on the Fetch. DO NOT USE cvel. (https://github.com/google-deepmind/mujoco/issues/2210#issuecomment-2476113820)
            forklift_velocimeter_id = self.mj_model.name2id("velocimeter_forklift",'sensor')
            forklift_gyroscope_id = self.mj_model.name2id("gyroscope_forklift",'sensor')
            forklift_quaternion_id = self.mj_model.name2id("global_quat_forklift",'sensor')
            # Sensor index
            forklift_velocimeter_sensor_index = self.mj_model.sensor_adr[forklift_velocimeter_id]
            forklift_gyroscope_sensor_index = self.mj_model.sensor_adr[forklift_gyroscope_id]
            forklift_quaternion_sensor_index = self.mj_model.sensor_adr[forklift_quaternion_id]
            # Sensor dimension
            forklift_velocimeter_sensor_dim = self.mj_model.sensor_dim[forklift_velocimeter_id]
            forklift_gyroscope_sensor_dim = self.mj_model.sensor_dim[forklift_gyroscope_id]
            forklift_quaternion_sensor_dim = self.mj_model.sensor_dim[forklift_quaternion_id]
            # Append sensor data
            forklift_velocimeter_sensor_data = self.mj_data.sensordata[forklift_velocimeter_sensor_index:(forklift_velocimeter_sensor_index+forklift_velocimeter_sensor_dim)]
            forklift_gyroscope_sensor_data = self.mj_data.sensordata[forklift_gyroscope_sensor_index:(forklift_gyroscope_sensor_index+forklift_gyroscope_sensor_dim)]
            forklift_quaternion_sensor_data = self.mj_data.sensordata[forklift_quaternion_sensor_index:(forklift_quaternion_sensor_index+forklift_quaternion_sensor_dim)]
            self.forklift_currentx_vel = forklift_velocimeter_sensor_data[0]
            self.forklift_currenty_vel = forklift_velocimeter_sensor_data[1]
            self.forklift_currenttheta_vel = forklift_gyroscope_sensor_data[2]

            try:
                quaternion_vec = R.from_quat(np.array([forklift_quaternion_sensor_data[1],
                                                       forklift_quaternion_sensor_data[2],
                                                       forklift_quaternion_sensor_data[3],
                                                       forklift_quaternion_sensor_data[0]]))
                rot_mat = quaternion_vec.as_matrix()
                self.forklift_current_theta = np.arctan2(rot_mat[1,0],rot_mat[0,0])
            except:
                # The initial query gives an incorrect quaternion (the norm of the quaternion-output is not ==1), so we try to catch it and throw out a deafult 0-value.
                self.forklift_current_theta = 0

        # Set control commands by simple PID control defined in "control_commands.py"
        # For Summit
        if (self._robot_list[0]):
            # 2026-11-18 (user: "tune the MB PIDs if you need to"): gains from the rosparam "/mujoco/summit_vel_pid" ([Kp x, y, yaw, Ki x, y, yaw,
            # Kd x, y, yaw]), read once; missing = the gains below (unchanged). Why: with the yaw Kd 0.3 the yaw loop chatters at the actuator
            # limit (D = Kd (e - e_last) / dt at 1 kHz, gear 50, yaw inertia ~6 kg m^2: each step the D term answers a rate change with ~2.5
            # times it in the other direction -> +-500 N m square wave in 91 % of steps, run YL10M); the base then turns on the average of
            # that wave: gain ~0.75, lagging ("qpd/base_response_fit.py"). Offline ("yawload/pid_tune.py", the playground, the engine's PID on
            # the model's sensors): yaw Kp 12, Ki 10, Kd 0.05 -> no saturation, gain 0.997, 63 % rise 0.022 s, no overshoot. x / y unchanged
            # (stable: gain 0.995, rise 0.13 s).
            if not hasattr(self, '_summit_pid'):
                g = rospy.get_param('/mujoco/summit_vel_pid', None)
                self._summit_pid = ([25.0,25.0,12.0], [0.3,0.3,0.3], [1.3,1.3,0.3])
                if g is not None:
                    g = [float(v) for v in g]; self._summit_pid = (g[0:3], g[3:6], g[6:9])
                rospy.loginfo("MuJoCo engine: Summit velocity PID Kp %s Ki %s Kd %s%s" % (self._summit_pid + ('' if g is None else ' (/mujoco/summit_vel_pid)',)))
            self.summit_control_commands.vel_PID(self._summit_pid[0], 
                                                 self._summit_pid[1], 
                                                 self._summit_pid[2], 
                                                 [self.summit_currentx_vel,self.summit_currenty_vel,self.summit_currenttheta_vel],
                                                 self.summit_current_theta-self.summit_initial_theta,
                                                 self.summit_base_name)
            self.summit_control_commands.wheel_PID(20, 0.3, 0.01, self.summit_current_whl_vel,self.summit_base_name)

        # For Fetch
        if (self._robot_list[1]):
            self.fetch_control_commands.vel_PID([25.0,25.0,12.0], 
                                                [0.3,0.3,0.3], 
                                                [1.3,1.3,0], 
                                                [self.fetch_currentx_vel,self.fetch_currenty_vel,self.fetch_currenttheta_vel],
                                                self.fetch_current_theta-self.fetch_initial_theta,
                                                self.fetch_base_name)
            
        # For Forklift
        if (self._robot_list[2]):
            self.forklift_control_commands.vel_PID([25.0,25.0,12.0], 
                                                   [0.3,0.3,0.3], 
                                                   [1.3,1.3,0.3], 
                                                   [self.forklift_currentx_vel,self.forklift_currenty_vel,self.forklift_currenttheta_vel],
                                                   self.forklift_current_theta-self.forklift_initial_theta,
                                                   self.forklift_base_name)
        
        ################################################
        # In order to keep the MuJoCo viewer frame-rate in sync with the engine.
        # Don't want the viewer to lag behind the engine.

        if not self.mj_viewer.is_key_registered_to_pause_program_safe() or \
            self.mj_viewer.is_key_registered_to_step_to_next_safe():

            # - render current view:
            steps = round(1/self._rate_Hz/self.mj_model._model.opt.timestep)
            for i in range(steps):
                self._apply_caster_scrub()   # 2026-11-15: caster scrub torque (only if the model defines it)
                self._apply_cart_yaw_noise()   # 2026-11-28: optional random yaw torque on the cart (/mujoco/cart_yaw_torque_noise; off by default)
                mujoco.mj_step(self.mj_model._model, self.mj_data._data)
                self._log_yaw_forces()   # 2026-11-18: optional base yaw force log (MJ_YAW_FORCE_LOG; off by default)
            
            self.mj_viewer.reset_key_registered_to_step_to_next_safe()
        
        sim_time_msg = Clock()
        sim_time_msg.clock = rospy.Time.from_sec(self.mj_data.time)
        self.clock_pub.publish(sim_time_msg)

        # # Extract only what the viewer needs to render
        # state_to_send = {
        #     'qpos': self.mj_data.qpos.copy(),
        #     'qvel': self.mj_data.qvel.copy(),
        #     'time': self.mj_data.time
        # }
        # self.queue_muj_data.put(state_to_send)

        # process GUI interrupts
        self.mj_viewer.process_safe()

        # Update mj_viewer with specified frequency
        if self.i == 0:

            self.mj_viewer.update_safe()
            self.mj_viewer.render_safe()
            self.i=self.steps_per_render-1

            # Set "if_viewport_preview" to True (input "_update" function) when you want to plot the viewport's view
            if self.if_viewport_preview:
                # - capture view:
                viewport_data = self.mj_viewer.acquire_viewport_frames_safe()
                if( not (viewport_data["frame_buffer"] == [])):
                    # image = viewport_data["frame_buffer"]
                    # np.reshape(image, (-1,1))
                    # std_dev=np.std(image)
                    # print(std_dev)
                    img = cv2.cvtColor(viewport_data["frame_buffer"], cv2.COLOR_RGB2BGR)
                    # img = cv2.flip(img, 0)
                    img = cv2.resize(img, (self._viewport["width"], self._viewport["height"]))
                    self.viewport_video.write(img)

                    # Prepare CompressedImage message
                    viewport_img_msg = CompressedImage()
                    viewport_img_msg.header.stamp = rospy.Time.now()
                    viewport_img_msg.header.frame_id = "camera_link"
                    viewport_img_msg.format = "jpeg"

                    # Compress the frame to JPEG (Quality 80 is usually the sweet spot)
                    # This turns the 6MB raw frame back into a small JPEG buffer
                    success, encoded_img = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                    
                    if success:
                        viewport_img_msg.data = np.array(encoded_img).tobytes()
                        self.pub_viewport.publish(viewport_img_msg)

                    # viewport_cam = self.bridge.cv2_to_imgmsg(img, "bgr8")
                    # viewport_cam.header.frame_id = "rear"
                    # # Current time
                    # curr_time = rospy.Time.now()
                    # viewport_cam.header.stamp = curr_time
                    # self.pub_viewport.publish(viewport_cam)
                    
                    cv2.waitKey(int(1000/self._rate_Hz))

            # Set "if_camera_preview" to True (input "_update" function) when you want to plot the cameras mounted on the WAM
            # Rendering of sensor cameras takes long!! Reduce update frequency to maintain real time simulation!
            if self.if_camera_preview:

                self.mj_viewer.render_sensor_cameras_safe()

                # - capture view:
                camera_sensor_data = self.mj_viewer.acquire_sensor_camera_frames_safe()

                # render captured views on cv2      
                cv2_capture_window = []
                for camera_buf, frame_time_stamp in zip(camera_sensor_data["frame_buffer"].items(),camera_sensor_data["frame_stamp"].items()):
                    img = cv2.cvtColor(camera_buf[1], cv2.COLOR_RGB2BGR)
                    img = cv2.flip(img, 0)
                    img = cv2.resize(img, (int(img.shape[1] * self.h_min / img.shape[0]), self.h_min))
                    # if self._write_to: #[NOT-USED: Implementation to save frames directly]
                    #     imageio.imwrite(
                    #         "{}/{}_{}.png".format(self._write_to, camera_buf[0].replace("/", "_"), frame_time_stamp[1]), 
                    #         img
                    #     )
                    cv2_capture_window.append(img)
                # Write depth-image (check if we have actually enabled depth-sensor capabilities in the camera-plugin used when defining a camera-sensor.)
                # if self._write_to: #[NOT-USED: Implementation to save frames directly]
                #     for camera_depth_buf, frame_time_stamp in zip(camera_sensor_data["depth_buffer"].items(),camera_sensor_data["frame_stamp"].items()):
                #         # Covert float-type gray-scale to uint8 (https://stackoverflow.com/a/60014123/19163020)
                #         uint_8_img = (camera_depth_buf[1]*255).astype(np.uint8)
                #         imageio.imwrite(
                #             "{}/{}_{}_gray.png".format(self._write_to, camera_depth_buf[0].replace("/", "_"), frame_time_stamp[1]), 
                #             uint_8_img
                #         )
                hoz_cat_img = cv2.hconcat(cv2_capture_window)
                cv2.imshow("camera views",hoz_cat_img)
                self.camera_video.write(hoz_cat_img)

                # Prepare CompressedImage message
                camera_img_msg = CompressedImage()
                camera_img_msg.header.stamp = rospy.Time.now()
                camera_img_msg.header.frame_id = "camera_link"
                camera_img_msg.format = "jpeg"

                # Compress the frame to JPEG (Quality 80 is usually the sweet spot)
                # This turns the 6MB raw frame back into a small JPEG buffer
                success, encoded_img = cv2.imencode('.jpg', hoz_cat_img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                
                if success:
                    camera_img_msg.data = np.array(encoded_img).tobytes()
                    self.pub_rear_cam.publish(camera_img_msg)

                cv2.waitKey(int(1000/self._rate_Hz))

        self.i-=1

        # Publish link_states and joint_states
        self.state_pub.pub_joint_states(self.mj_data.time)
        self.state_pub.pub_link_states()
        self.state_pub.pub_sensor_states(self.mj_data.time)

        # Publish simulation time
        self.simtime.data = self.mj_data.time
        self.pub_time.publish(self.simtime)
    
    def muj_viewer(self,queue_muj_data):
        # --- CORE ISOLATION ---
        # Pin this viewer process exclusively to Core 7
        try:
            # '0' refers to the current process (the child process)
            os.sched_setaffinity(0, {8})
            print(f"[Viewer] Process started and pinned to CPU core(s): {os.sched_getaffinity(0)}")
        except Exception as e:
            print(f"[Viewer] Could not pin to core 8: {e}")
        # ----------------------
        
        # 1. Re-initialize the Model in the new process
        # We need the path, which you should store in self.xml_path
        local_model = MjModel.from_xml_path(self.xml_path)
        local_data = MjData(local_model)

        # Calculate rendering freq
        self.i = 0
        
        # 2. Re-initialize the viewer in the new process
        local_viewer = mujoco_viewer.MujocoViewer(
            local_model._model, local_data._data, 
            title="Mujoco-Engine-Viewer",
            sensor_config=self._camera_config,
            window_size=(1280, 720)
        )

        while True:
            # Wait for the data to be loaded (we can afford this because the dat will be made available at each tick)
            state = queue_muj_data.get() # Receive the arrays
            # Update the local viewer-process MjData instance
            np.copyto(local_data.qpos, state['qpos'])
            np.copyto(local_data.qvel, state['qvel'])
            local_data.time = state['time']

            # stepping if needed
            if not local_viewer.is_key_registered_to_pause_program_safe() or \
                local_viewer.is_key_registered_to_step_to_next_safe():

                # - render current view:
                steps = round(1/self._rate_Hz/self.mj_model._model.opt.timestep)
                for i in range(steps):
                    mujoco.mj_step(self.mj_model._model, local_data._data)
                
                local_viewer.reset_key_registered_to_step_to_next_safe()

            # process GUI interrupts
            local_viewer.process_safe()

            if self.i == 0:

                local_viewer.update_safe()
                local_viewer.render_safe()
                self.i=self.steps_per_render-1

                # Set "if_viewport_preview" to True (input "_update" function) when you want to plot the viewport's view
                if self.if_viewport_preview:
                    # - capture view:
                    viewport_data = local_viewer.acquire_viewport_frames_safe()
                    if( not (viewport_data["frame_buffer"] == [])):
                        # image = viewport_data["frame_buffer"]
                        # np.reshape(image, (-1,1))
                        # std_dev=np.std(image)
                        # print(std_dev)
                        img = cv2.cvtColor(viewport_data["frame_buffer"], cv2.COLOR_RGB2BGR)
                        # img = cv2.flip(img, 0)
                        img = cv2.resize(img, (self._viewport["width"], self._viewport["height"]))
                        self.viewport_video.write(img)
                        cv2.waitKey(int(1000/self._rate_Hz))

                # Set "if_camera_preview" to True (input "_update" function) when you want to plot the cameras mounted on the WAM
                # Rendering of sensor cameras takes long!! Reduce update frequency to maintain real time simulation!
                if self.if_camera_preview:

                    local_viewer.render_sensor_cameras_safe()

                    # - capture view:
                    camera_sensor_data = local_viewer.acquire_sensor_camera_frames_safe()

                    # render captured views on cv2      
                    cv2_capture_window = []
                    for camera_buf, frame_time_stamp in zip(camera_sensor_data["frame_buffer"].items(),camera_sensor_data["frame_stamp"].items()):
                        img = cv2.cvtColor(camera_buf[1], cv2.COLOR_RGB2BGR)
                        img = cv2.flip(img, 0)
                        img = cv2.resize(img, (int(img.shape[1] * self.h_min / img.shape[0]), self.h_min))
                        # if self._write_to: #[NOT-USED: Implementation to save frames directly]
                        #     imageio.imwrite(
                        #         "{}/{}_{}.png".format(self._write_to, camera_buf[0].replace("/", "_"), frame_time_stamp[1]), 
                        #         img
                        #     )
                        cv2_capture_window.append(img)
                    # Write depth-image (check if we have actually enabled depth-sensor capabilities in the camera-plugin used when defining a camera-sensor.)
                    # if self._write_to: #[NOT-USED: Implementation to save frames directly]
                    #     for camera_depth_buf, frame_time_stamp in zip(camera_sensor_data["depth_buffer"].items(),camera_sensor_data["frame_stamp"].items()):
                    #         # Covert float-type gray-scale to uint8 (https://stackoverflow.com/a/60014123/19163020)
                    #         uint_8_img = (camera_depth_buf[1]*255).astype(np.uint8)
                    #         imageio.imwrite(
                    #             "{}/{}_{}_gray.png".format(self._write_to, camera_depth_buf[0].replace("/", "_"), frame_time_stamp[1]), 
                    #             uint_8_img
                    #         )
                    hoz_cat_img = cv2.hconcat(cv2_capture_window)
                    cv2.imshow("camera views",hoz_cat_img)
                    self.camera_video.write(hoz_cat_img)

                    
                    rear_cam = self.bridge.cv2_to_imgmsg(hoz_cat_img, "bgr8")
                    rear_cam.header.frame_id = "rear"
                    # Current time
                    curr_time = rospy.Time.now()
                    rear_cam.header.stamp = curr_time
                    self.pub_rear_cam.publish(rear_cam)

                    cv2.waitKey(int(1000/self._rate_Hz))
                
            self.i-=1
        
    
