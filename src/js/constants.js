// ROS related commands
// Use a placeholder value that will be updated at runtime
export let AlterEgoVersion = 2;
export let NUC_BASE_IP = '192.168.88.110';  
export let NUC_VISION_IP = '192.168.88.111';  
export let ROS_MASTER_URI = `export ROS_MASTER_URI=http://${NUC_BASE_IP}:11311`;
export let ROS_IP = `export ROS_IP=${NUC_BASE_IP}`;
export let ROS_HOSTNAME = `export ROS_HOSTNAME=${NUC_BASE_IP}`;
export let ROS_IP_LOCAL = `export ROS_IP=${NUC_VISION_IP}`;
export let ROS_HOSTNAME_LOCAL = `export ROS_HOSTNAME=${NUC_VISION_IP}`;

export const ROS_CATKIN_WS = '~/catkin_ws';  // Default: '~/catkin_ws'
export const ROS_SRC_FOLDER = '/src/AlterEGO_Adriano';  // Default: '/src/AlterEGO_v2'
export const ROS_CATKIN_WS_LOCAL = '~/AlterEGO_Adriano/catkin_ws';  // Default: '~/AlterEGO_v2/catkin_ws'

// export const NUC_BASE_IP    = '192.168.0.110';      // Check and modify same const in webapp.js
// export const ROS_CATKIN_WS  = '~/catkin_ws';  // Default: '~/catkin_ws'
// export const ROS_SRC_FOLDER = '/src/AlterEGO_Adriano';  // Default: '/src'
// export const ROS_CATKIN_WS_LOCAL = '~/AlterEGO_Adriano/catkin_ws';  // Default: '~/catkin_ws'
// export const ROS_MASTER_URI = 'export ROS_MASTER_URI=http://192.168.0.110:11311';  // Default: 'export ROS_MASTER_URI=http://localhost:11311'
// export const ROS_IP         = 'export ROS_IP=192.168.0.110'
// export const ROS_HOSTNAME   = 'export ROS_HOSTNAME=192.168.0.110'
// export const ROS_IP_LOCAL         = 'export ROS_IP=192.168.0.111'
// export const ROS_HOSTNAME_LOCAL   = 'export ROS_HOSTNAME=192.168.0.111'

export let ROS_COMMANDS = {
    SETUP: ROS_MASTER_URI + ' && ' + ROS_IP + ' && ' + ROS_HOSTNAME + ' && source /opt/ros/noetic/setup.bash && source ' + ROS_CATKIN_WS + '/devel/setup.bash',
    SETUP_LOCAL: ROS_MASTER_URI + ' && ' + ROS_IP_LOCAL + ' && ' + ROS_HOSTNAME_LOCAL + ' &&  source /opt/ros/noetic/setup.bash && source ' + ROS_CATKIN_WS_LOCAL + '/devel/setup.bash',
    // + launches still waiting for a master (roslaunch --wait, 2026-12-02): they would join the next master as duplicates.
    CLEANUP: 'source /opt/ros/noetic/setup.bash && rosnode kill -a && killall -9 rosmaster; pkill -INT -f "[r]oslaunch --wait"; true',
    CLEAR_LOG: 'truncate -s 0 ' + ROS_CATKIN_WS + ROS_SRC_FOLDER + '/alterego_robot/config/SystemCheck.txt'
};

// Function to update the IP address called in main.js
export async function initializeConfig() {
    try {
        const response = await fetch('/api/config');
        if (response.ok) {
            const config = await response.json();
            NUC_BASE_IP = config.NUC_BASE_IP;
            NUC_VISION_IP = config.NUC_VISION_IP || NUC_VISION_IP;
            const oldVersion = AlterEgoVersion;
            AlterEgoVersion = config.AlterEgoVersion || AlterEgoVersion;
            if (oldVersion !== AlterEgoVersion) {
                console.log(`AlterEgoVersion updated from ${oldVersion} to ${AlterEgoVersion}`);
            }
            
            // Update derived values
            ROS_MASTER_URI = `export ROS_MASTER_URI=http://${NUC_BASE_IP}:11311`;
            ROS_IP = `export ROS_IP=${NUC_BASE_IP}`;
            ROS_HOSTNAME = `export ROS_HOSTNAME=${NUC_BASE_IP}`;
            ROS_IP_LOCAL = `export ROS_IP=${NUC_VISION_IP}`;
            ROS_HOSTNAME_LOCAL = `export ROS_HOSTNAME=${NUC_VISION_IP}`;
            
            // Update ROS_COMMANDS
            ROS_COMMANDS.SETUP = ROS_MASTER_URI + ' && ' + ROS_IP + ' && ' + ROS_HOSTNAME + ' && source /opt/ros/noetic/setup.bash && source ' + ROS_CATKIN_WS + '/devel/setup.bash';
            ROS_COMMANDS.SETUP_LOCAL = ROS_MASTER_URI + ' && ' + ROS_IP_LOCAL + ' && ' + ROS_HOSTNAME_LOCAL + ' &&  source /opt/ros/noetic/setup.bash && source ' + ROS_CATKIN_WS_LOCAL + '/devel/setup.bash';
            
            // Aggiorna i comandi di lancio DOPO aver aggiornato AlterEgoVersion
            updateLaunchCommands();            
            console.log(`Config initialized with NUC_BASE_IP: ${NUC_BASE_IP}, NUC_VISION_IP: ${NUC_VISION_IP}`);
        }
    } catch (error) {
        console.error('Failed to initialize config:', error);
    }
}

// Workflow Routines
export const STATE = {
    RESTART_AUTO:              -1,
    INIT:                       0,
    ACTIVATE_ROBOT:             1,
    STAND_UP:                   2,
    WORK_MODE:                  3,
    PAUSED:                     4,
    DOCKED:                     5,
    RECOVERY_FROM_EMERGENCY:    6,
    POWER_OFF_NUCS:             7
};

// Launch commands for different ROS nodes - inizialmente vuoti
export let LAUNCH_COMMANDS = {
    // Core Nodes
    ROSCORE: 'roscore',
    USB_DETECTOR: 'rosrun alterego_robot usb_ports_detector.py',
    BATTERY_MONITOR: {
        START:      'cd ' + ROS_CATKIN_WS + ROS_SRC_FOLDER + '/utils/alterego_battery_status/ && ./battery_monitor.sh start',
        STOP:       'cd ' + ROS_CATKIN_WS + ROS_SRC_FOLDER + '/utils/alterego_battery_status/ && ./battery_monitor.sh stop',
        RESTART:    'cd ' + ROS_CATKIN_WS + ROS_SRC_FOLDER + '/utils/alterego_battery_status/ && ./battery_monitor.sh restart',
    }
};

// Autonomy (adriano_autonomy, VISION PC): proactivity, the autonomy tour, visitor distance, wave detector.
// OFF by default. Set ENABLED (and WAVE) to true only with the owner's permission: the node can speak and,
// after "start" on /<robot>/tour/command, drive. The package is not in the vision catkin workspace: ENV points at the
// trial copy, which must hold the 2026-11-30 autonomy.launch (it declares every argument in ARGS; roslaunch
// refuses an undeclared one).
// With ENABLED true the Settings "Start Tour" sends "start" to this tour; the old alterego_interaction tour never starts.
// Gesture manager (2026-12-01): at Start, the base runs gesture_control handover.launch (breath + handshake + JSON
// gestures such as the autonomy greeting wave WAVE_ELBOW_RIGHT_ONCE) INSTEAD of play_breath.launch (breath + handshake
// only). Never both: two writers on the arms. Workspace built on the base from gesture_control branch
// wave-accel-20261130 (e203c23). false = the production play_breath.launch as before (rollback).
export const GESTURE_MANAGER = {
    ENABLED: true,
    WS: '~/adriano-trial-20261130/wave-accel-ws',
    // = handover-20261123b/handover.launch, renamed: troubleshoot-routes.js reads a running handover.launch as a test.
    LAUNCH: '~/adriano-trial-20261130/gesture_manager.launch',
};
// 2026-12-01: speaker bearing from the 4 raw ReSpeaker channels (raw_doa.py beside the STT node). It only publishes
// /robot_adriano/sound_direction/{utterance,wake}; nothing turns yet. false = the STT exactly as before (rollback).
export const SOUND_DIRECTION = { ENABLED: false };
// 2026-12-01, owner: "Spontaneous head motions ... do them". Settings > Movimento "Movimenti spontanei della testa"
// (headIdle, default ON, with headMotion ON, not in the static mode): Start and Riprendi run the 23/11 head controller
// INSTEAD of face_tracking.launch: face_recognition.launch, the arbiter + lease stub on the base (the only writer of
// head/head_pos), head_attention (follows the closest face) + head_motion.py --serve on the vision, and the idle looks /
// sorry (autonomy node in the full mode, else head_behaviour_node.py). SCRIPT is on both NUCs (adriano_autonomy
// deployment/field-20261117/tools/head_stack.sh). Pausa / Home: "stop" (head to the centre, every node off).
export const HEAD_STACK = {
    SCRIPT: '~/adriano-trial-20261118/head_stack.sh',
    NODES: ['/head_command_arbiter', '/head_attention'],   // under /<robot>
};
const AUTONOMY_SRC = '~/adriano-trial-20261123/autonomy/src';
export const AUTONOMY = {
    ENABLED: true,   // owner 2026-12-01: run the 30/11 autonomy package
    WAVE: true,    // owner 2026-12-01: on by default; wave detector; needs frame_receiver.py on adriano-desktop TCP 8131 and the face_recognition frame patch
    // /usr/bin first: the nodes use "#!/usr/bin/env python3" and need the system Python with rospy, not a conda one.
    ENV: `export PATH=/usr/bin:$PATH ROS_PACKAGE_PATH=${AUTONOMY_SRC}:$ROS_PACKAGE_PATH PYTHONPATH=${AUTONOMY_SRC}/adriano_autonomy/src:$PYTHONPATH`,
    // output="screen" nodes: their output goes to a file, not to the webapp's 32 MiB exec buffer (full = child killed).
    LOG: '~/.ros/log/webapp_launch',
    // The values of launch/onsite_20261130.launch (RAG proxy 3337, context intents, lidar visitor range), except:
    // enable_base_follow false (it drives cmd_vel; owner: keep off). enable_social_events is added from WAVE;
    // enable_head_sorry / enable_head_idle_looks from the head controller (HEAD_STACK), see startAutonomy.
    // K2 (owner 2026-12-10): greetings 10 s apart between languages (reply_window_s, cooldown_s), 20 s before the next
    // round (burst_silence_s default 20).
    ARGS: 'proactivity_url:=http://10.70.114.3:3337/proxy/proactivity enable_engagement:=true ' +
          'proactivity_response_field:=answer proactivity_language_uppercase:=true ' +
          'proactivity_context_intent:=true enable_visitor_range:=true handshake_distance_m:=1.5 ' +
          'enable_tour:=true engage_idle_s:=4.0 tour_engage_while_moving:=false tour_ask_way:=true ' +
          'tour_ask_way_scan:=true proactivity_languages:=it,en,es regreet:=true reply_window_s:=10.0 ' +
          'cooldown_s:=10.0 enable_base_follow:=false ' +
          'social_camera_frame:=zed_left_672x376 tour_go_home:=true enable_say_tired:=true ' +
          'say_tired_url:=http://10.70.114.3:3337/proxy/text',
    FRAME_HOST: '10.70.114.3',
    FRAME_PORT: 8131,
    NODE: '/adriano_autonomy',
    DETECTOR: '/social_gesture_detector',   // under /<robot>
    TOUR_TOPIC: '/tour/command',            // under /<robot> (tour.py: base + "tour/command"), std_msgs/String
    TOUR_STATUS: '/tour/status',            // under /<robot>, latched JSON {"state": ...}
};

// Navigazione menu: the names nav2points accepts on target_location. nav2points looks them up in
// alterego_navigation config/adriano_config/points/points.yaml + keypoints.yaml (branch
// fix/nav2points-localization-obstacles-20261130): DockStation, Mostra1, and since 2026-12-03 Mostra2 and Mostra3
// (poses from the autonomy tour.py, not yet driven on the robot). Mostra4 removed 2026-12-10 (owner: too far).
// Add a name here only after it is in points.yaml AND keypoints.yaml, otherwise nav2points ignores it silently.
export const NAVIGATION_TARGETS = ['Mostra1', 'Mostra3', 'DockStation']; // owner 2026-12-10: Mostra2 removed
// "Sono a ..." (manual relocalization): the same poses as points.yaml (position x, y; orientation z, w), which
// nav2points also publishes on /initialpose. check_commands.mjs compares them with points.yaml.
export const NAVIGATION_POSES = {
    Mostra1: { x: 3.16955267863259, y: -3.4008164258714526, qz: -0.4194101132105157, qw: 0.9077968698650279 },
    Mostra3: { x: 5.450002, y: -14.431248, qz: 0.8910065241883678, qw: 0.4539904997395468 },
    DockStation: { x: 0.5, y: 0.2, qz: 0.9996061873276811, qw: 0.02 }
};

// Function to update all launch commands with the current AlterEgoVersion
export function updateLaunchCommands() {
    // Core Nodes
    LAUNCH_COMMANDS.IMU = `roslaunch --wait alterego_robot imu.launch AlterEgoVersion:=${AlterEgoVersion}`;
    LAUNCH_COMMANDS.DOCKING = `roslaunch --wait alterego_docking_controller docking.launch AlterEgoVersion:=${AlterEgoVersion}`;
    LAUNCH_COMMANDS.WHEELS = `roslaunch --wait alterego_robot wheels.launch AlterEgoVersion:=${AlterEgoVersion}`;

    // Body Movement Nodes
    LAUNCH_COMMANDS.PILOT = `roslaunch --wait alterego_robot pilot.launch AlterEgoVersion:=${AlterEgoVersion}`;
    LAUNCH_COMMANDS.BODY_ACTIVATION = `roslaunch --wait alterego_robot body_activation.launch AlterEgoVersion:=${AlterEgoVersion}`;
    LAUNCH_COMMANDS.BODY_MOVEMENT = `roslaunch --wait alterego_robot body_movement.launch AlterEgoVersion:=${AlterEgoVersion}`;
    
    // Additional Nodes
    LAUNCH_COMMANDS.FACE_EXPRESSION = `roslaunch --wait alterego_robot face_expressions.launch AlterEgoVersion:=${AlterEgoVersion}`;
    
    // Questi comandi non hanno bisogno del parametro AlterEgoVersion
    LAUNCH_COMMANDS.FACE_RECOGNITION = 'roslaunch --wait alterego_face_recognition face_recognition.launch';
    // Long launches write to a file: exec() buffers all stdout and kills the child at maxBuffer
    // (17 TTS kills since 1 Nov 2026). No single quotes here: executeLocal wraps in bash -c '...'.
    // Every roslaunch below runs with --wait (2026-12-02): with no master it waits for the one Avvia starts, instead of
    // starting its own on the PC it runs on (on 2 Dec gesture_manager.launch started one on the base and its crash
    // took that master down). Process patterns that match these launches allow the "--wait " (PAUSE_PROCS, stopAutonomy).
    const toLaunchLog = (name, cmd) => 'mkdir -p ~/.ros/log/webapp_launch && ' +
        '(find ~/.ros/log/webapp_launch -name "*.log" -mtime +14 -delete || true) && ' +
        cmd + ' >> ~/.ros/log/webapp_launch/' + name + '_$(date +%F_%H%M%S).log 2>&1';
    LAUNCH_COMMANDS.FACE_TRACKING = toLaunchLog('face_tracking', 'roslaunch --wait alterego_face_tracking face_tracking.launch');
    // face_recognition alone (= the second node of face_tracking.launch), for the head controller (HEAD_STACK)
    LAUNCH_COMMANDS.FACE_RECOGNITION_LOG = toLaunchLog('face_recognition', 'roslaunch --wait alterego_face_recognition face_recognition.launch');
    LAUNCH_COMMANDS.STT = 'roslaunch --wait alterego_conversation speech2text.launch 2>/dev/null';
    // The autonomy node speaks only after the STT node's bridge answers (bridge_ready); the bridge is off without this variable.
    LAUNCH_COMMANDS.STT2 = toLaunchLog('stt', (AUTONOMY.ENABLED ? 'ADRIANO_AUTONOMY_BRIDGE=1 ' : '') + (SOUND_DIRECTION.ENABLED ? 'ADRIANO_RAW_DOA=1 ' : '') + 'roslaunch --wait alterego_conversation speech2text_multilang.launch');
    LAUNCH_COMMANDS.TTS = toLaunchLog('tts', 'roslaunch --wait alterego_text2speech text2speech_prefetch.launch');
    LAUNCH_COMMANDS.SET_VOLUME_FIX = '/home/alterego-vision/AlterEGO_Adriano/set_volume_at_startup.sh';
    // Owner 2026-12-10: speech2text_multilang.launch has respawn="true": end its roslaunch first (as STOP_STT_LAUNCH in
    // workflow.js), or roslaunch starts the killed node again in 3 s. The old first path (./home/...) never existed.
    // 2026-12-14: one rosnode kill per node. "rosnode kill A B" stops NOTHING when one name is unknown (it exits 1 at the
    // name check), and the pkill above has already ended speech2text: the voice node stayed up, Pausa never completed
    // (8 of 10 since 12-08). kill_speech.sh is not executable on the robot (mode 644): it never runs.
    LAUNCH_COMMANDS.KILL_SPEECH = 'pkill -INT -f "[r]oslaunch (--wait )?alterego_conversation speech2text_multilang"; /home/alterego-vision/kill_speech.sh; rosnode kill /robot_adriano/text2speech; rosnode kill /robot_adriano/speech2text';
    LAUNCH_COMMANDS.NAVIGATION = "roslaunch --wait alterego_navigation 'autonomous_nav new.launch'";   // John's map tempio_laser1 (2026-11-23)
    LAUNCH_COMMANDS.SAY_TIRED = 'roslaunch --wait alterego_say_tired say_tired.launch';
    LAUNCH_COMMANDS.SAY_MOVE_OVER = 'roslaunch --wait alterego_adjust_docking say_move_over.launch';
    LAUNCH_COMMANDS.BREATH = GESTURE_MANAGER.ENABLED
        ? toLaunchLog('gesture_manager', `source ${GESTURE_MANAGER.WS}/devel/setup.bash && roslaunch --wait ${GESTURE_MANAGER.LAUNCH}`)
        : 'roslaunch --wait alterego_rosbags_play play_breath.launch';
    // Tour (alterego_interaction on the vision PC): navigation server first, then the tour state machine.
    LAUNCH_COMMANDS.TOUR_NAVIGATION = toLaunchLog('tour_navigation', 'roslaunch --wait alterego_interaction navigation.launch');
    LAUNCH_COMMANDS.TOUR_STATE_MACHINE = toLaunchLog('tour_state_machine', 'roslaunch --wait alterego_interaction state_machine.launch');
    LAUNCH_COMMANDS.TOUR_NODES = ['/obstacle_manager', '/navigation_server', '/top_level_state_machine_node'];
    
    // Additional constants
    LAUNCH_COMMANDS.TARGET_LOC = 'Mostra1';
    LAUNCH_COMMANDS.DOCK_STATION = 'DockStation';    
    LAUNCH_COMMANDS.ADJUST_DOCKING = '/adjust_docking';
    // Both gesture_manager.launch nodes are required="true": killing one ends the launch; both are named for clarity.
    LAUNCH_COMMANDS.BREATH_NODE = GESTURE_MANAGER.ENABLED ? '/bag_gesture_manager_node' : '/rosbag_play';   // Start's check
    LAUNCH_COMMANDS.STOP_BREATH = GESTURE_MANAGER.ENABLED ? '/bag_gesture_manager_node /robot_adriano/gesture_manager_node' : '/rosbag_play';
    
    // Stop Body Movement Nodes
    LAUNCH_COMMANDS.STOP_PILOT = {
        R_CTRL: '/right/arms_compliant_control_node',
        L_CTRL: '/left/arms_compliant_control_node',
        INBOUND: '/inbound_data',
        SOCKET: '/socket'
    };
    
    LAUNCH_COMMANDS.STOP_BODY_ACTIVATION = {
        R_ARM: '/right/qb_manager',
        L_ARM: '/left/qb_manager',        
    };
    
    LAUNCH_COMMANDS.STOP_BODY_MOVEMENT = {
        R_ARM: '/right/arm_inv_dyn',
        L_ARM: '/left/arm_inv_dyn',
        HEAD: '/head/head_inv_kin',
        R_MAIN: '/right/arm_inv_kin_main',
        L_MAIN: '/left/arm_inv_kin_main',
        PITCH: '/pitch_correction'
    };
    
    // Stop Additional Nodes
    LAUNCH_COMMANDS.STOP_TTS = '/text2speech';
    LAUNCH_COMMANDS.STOP_STT = '/speech2text';
    LAUNCH_COMMANDS.STOP_FACE_EXPRESSION = '/face_expressions';
    LAUNCH_COMMANDS.STOP_FACE_RECOGNITION = '/face_recognition';
    LAUNCH_COMMANDS.STOP_FACE_TRACKING = '/face_tracker';
    
    // Stop Navigation Nodes
    LAUNCH_COMMANDS.STOP_NAVIGATION = {
        AMCL: '/amcl',
        LIDAR: '/lidar',
        MOVE_BASE: '/move_base',
        MAP_SERVER: '/map_server',
        MAP_SERVER_OBSTACLE: '/map_server_obstacle',
        NAVIGATION: '/navigation',
        VIS_ROBOT: '/visualize_robot'
    };
    console.log('====== LAUNCH COMMANDS ======');
    console.log('Core Nodes:');
    console.log(`- IMU: ${LAUNCH_COMMANDS.IMU}`);
    console.log(`- DOCKING: ${LAUNCH_COMMANDS.DOCKING}`);
    console.log(`- WHEELS: ${LAUNCH_COMMANDS.WHEELS}`);
    console.log('Body Movement:');
    console.log(`- PILOT: ${LAUNCH_COMMANDS.PILOT}`);
    console.log(`- BODY_ACTIVATION: ${LAUNCH_COMMANDS.BODY_ACTIVATION}`);
    console.log(`- BODY_MOVEMENT: ${LAUNCH_COMMANDS.BODY_MOVEMENT}`);
    console.log('===========================');
}

// Launch commands for different ROS nodes
// export const LAUNCH_COMMANDS = {

//     // Core Nodes
//     ROSCORE: 'roscore',
//     USB_DETECTOR: 'rosrun alterego_robot usb_ports_detector.py',
//     IMU: 'roslaunch alterego_robot imu.launch AlterEgoVersion:=2',
//     DOCKING: 'roslaunch alterego_docking_controller docking.launch AlterEgoVersion:=2',
//     WHEELS: 'roslaunch alterego_robot wheels.launch AlterEgoVersion:=2',
    
//     // Body Movement Nodes
//     PILOT: 'roslaunch alterego_robot pilot.launch AlterEgoVersion:=2',    
//     BODY_ACTIVATION: 'roslaunch alterego_robot body_activation.launch AlterEgoVersion:=2',
//     BODY_MOVEMENT: 'roslaunch alterego_robot body_movement.launch AlterEgoVersion:=2',
    
//     // Additional Nodes
//     FACE_EXPRESSION: 'roslaunch alterego_robot face_expressions.launch AlterEgoVersion:=2',
//     FACE_RECOGNITION: 'roslaunch alterego_face_recognition face_recognition.launch',
//     FACE_TRACKING: 'roslaunch alterego_face_tracking face_tracking.launch',
//     STT: 'roslaunch alterego_conversation speech2text.launch 2>/dev/null',
//     TTS: 'roslaunch alterego_text2speech text2speech.launch',
//     KILL_SPEECH: './home/alterego-vision/kill_speech.sh',
//     NAVIGATION: 'roslaunch alterego_navigation autonomous_nav.launch',
//     SAY_TIRED: 'roslaunch alterego_adjust_docking say_tired.launch',
//     SAY_MOVE_OVER: 'roslaunch alterego_adjust_docking say_move_over.launch',

//     // Play ROSBAGS
//     BREATH:'roslaunch alterego_rosbags_play play_breath.launch',
    
//     // Additional constants
//     TARGET_LOC: 'Mostra1',
//     DOCK_STATION: 'DockStation',    
//     ADJUST_DOCKING: '/adjust_docking',
//     STOP_BREATH: '/rosbag_play',

//     // Stop Body Movement Nodes
//     STOP_PILOT: {
//         R_CTRL: '/right/arms_compliant_control_node',
//         L_CTRL: '/left/arms_compliant_control_node',
//         INBOUND:'/inbound_data',
//         SOCKET: '/socket'
//     },
//     STOP_BODY_ACTIVATION: {
//         R_ARM:  '/right/qb_manager',
//         L_ARM:  '/left/qb_manager',        
//     },
//     STOP_BODY_MOVEMENT: {
//         R_ARM:  '/right/arm_inv_dyn',
//         L_ARM:  '/left/arm_inv_dyn',
//         HEAD:   '/head/head_inv_kin',
//         R_MAIN: '/right/arm_inv_kin_main',
//         L_MAIN: '/left/arm_inv_kin_main',
//         PITCH:  '/pitch_correction'
//     },

//     // Stop Additional Nodes
//     STOP_TTS:               '/text2speech',
//     STOP_STT:               '/speech2text',
//     STOP_FACE_EXPRESSION:   '/face_expressions',
//     STOP_FACE_RECOGNITION:  '/face_recognition',
//     STOP_FACE_TRACKING:     '/face_tracker',
    
//     // Stop Naviagation Nodes
//     STOP_NAVIGATION: {
//         AMCL: '/amcl',
//         LIDAR: '/lidar',
//         MOVE_BASE: '/move_base',
//         MAP_SERVER: '/map_server',
//         MAP_SERVER_OBSTACLE: '/map_server_obstacle',
//         NAVIGATION: '/navigation',
//         VIS_ROBOT: '/visualize_robot'
//     }

// };

// UI States
export const UI_STATES = {
    POWER_OFF: {
        color: '#ef4444',
        text: 'spenta'
    },
    POWER_ON: {
        color: '#22c55e',
        text: 'accesa'
    },
    SYSTEM_READY: {
        color: '#eab308',
        text: 'pronto'
    },
    SYSTEM_RUNNING: {
        color: '#22c55e',
        text: 'al lavoro'
    },
    BATTERY_ALERT: {
        color: '#eab308',
        text: 'Battery: '
    },
    BATTERY_OK: {
        color: '#22c55e',
        text: 'Battery: '
    }
};   

// Initialize launch commands with default version
updateLaunchCommands();

// UI Strings, add localization, further use
// export const TEXT_EN = {
//     START_ROBOT_STR:        'Start Robot',
//     PAUSE_STR:              'Pause',
//     PLAY_STR:               'Play',
//     HOME_STR:               'Home',
//     POWER_OFF_STR:          'Power Off',
//     SETTINGS_STR:           'Settings',
//     CLOSE_STR:              'Close App',
//     ADMIN_MENU_STR:         'Admin Menu',
//     SYSTEM_STATUS_STR:      'System Status',
//     SS_POWER_STR:           'Power: Off',
//     SS_BATTERY_STR:         'Battery',
//     SS_STATUS_STR:          'Status: Ready'
// }