/* The camera service only observes and plans. Motion is confined to the
 * existing RS control lock, feedback, stop and action path in rebot-ros-ui. */
(function () {
  'use strict';
  const words = {
    mountLabel: ['相机安装', 'Camera mount'], wrist: ['装在腕部', 'On wrist'], fixed: ['固定俯拍', 'Fixed overhead'],
    fixedTitle: ['固定相机标定', 'Fixed camera calibration'], readTCP: ['读 TCP', 'Read TCP'],
    tableZ: ['桌面 Z (mm)', 'Table Z (mm)'], readOK: ['已填入当前 TCP 的 X、Y。', 'Current TCP X and Y entered.'],
    fixedTip: ['先检查棋盘，再按图中 A、B、C 填写基座坐标。可手动将空夹爪中心移到各点正上方，静止后读取 TCP 的 X、Y。无需接触棋盘。',
      'Check the board to locate A, B and C. Enter base coordinates or position the open gripper above each corner, hold still and read TCP X and Y. No contact needed.'],
    fixedSolve: ['用 A、B 定位，C 复核。移开机械臂，保持棋盘完整可见，再计算标定。',
      'A and B locate the board. C checks it. Move the arm clear and keep the full board in view.'],
    fixedVerify: ['保持相机和棋盘不动，再拍一帧复核。保存后，此设备旧的标定和点位将失效。',
      'Keep the camera and board still. Verify with another frame. Saving replaces this camera’s calibration and teaching points.'],
    fixedView: ['把空夹爪停在不遮挡工作区的高位，让俯拍相机看清物块和收纳位。静止半秒后记录。',
      'Park the empty gripper high and clear of all parts and slots. Hold still for half a second before recording.'],
    fixed_reference: ['请填写桌面 Z 和 A、B、C 的基座 XY。A 到 B 应为 8 格，误差不超过 3 mm。',
      'Enter table Z and base XY for A, B and C. A to B must span 8 squares within 3 mm.'],
    fixed_check: ['C 点复核偏差超过 4 mm，请核对角点顺序和基座坐标。', 'C differs by over 4 mm. Check corner order and base coordinates.'],
    fixed_fit: ['深度与棋盘格不一致，请核对格长、打印比例和相机对齐。', 'Depth and board disagree. Check print scale, square size and alignment.'],
    mount: ['已保存的标定属于另一种安装方式。移动相机后请重新标定。', 'Saved calibration uses a different mount. Recalibrate after moving the camera.'],
    sceneTitle: ['三维桌面', '3D tabletop'], scan: ['扫描桌面', 'Scan table'], clearScene: ['清除快照', 'Clear scan'],
    urdf: ['腕部 D435i · URDF 免标定', 'Wrist D435i · URDF'],
    urdfTitle: ['D435i 免标定建图', 'D435i tabletop scan'],
    urdfSelect: ['请在「抓取图像源」选择外接 D435i，等待相机列表更新。', 'Choose an external D435i under Pick camera and wait for the device list.'],
    urdfConnect: ['在「控制」连接本机 ROS，接入 D435i 后即可扫描。', 'Connect to ROS in Control and attach a D435i to scan.'],
    urdfGravity: ['重力补偿期间请保持当前模式。结束采集后可切换。', 'Finish gravity compensation capture before changing modes.'],
    urdfTip: ['使用 D435i 标准支架和实时关节角估算位置。扫描只更新三维场景。抓取前需核对实测位置。',
      'Uses the D435i mount model and measured joints. Scanning only updates the 3D view. Check the measured position before picking.'],
    urdf_camera: ['URDF 模式需要标准腕部支架和 D435i 相机。', 'URDF mode needs the standard wrist bracket and a D435i.'],
    urdf_reference: ['实测位置与估计值不符，已停止。核对物块中心、桌面高度和相机支架。',
      'Stopped. Check the part centre, table height and camera bracket against the preview.'],
    referenceTip: ['以底座安装面为桌面。请独立实测物块中心相对基座的 X、Y，误差需在 4 mm 内。请勿照抄预览值。',
      'The table must be flush with the base. Independently measure the part centre in base X and Y, within 4 mm. Do not copy the preview.'],
    referenceX: ['实测 X (mm)', 'Measured X (mm)'], referenceY: ['实测 Y (mm)', 'Measured Y (mm)'],
    previewOnly: ['仅供查看，不能抓取', 'View only · picking unavailable'],
    sweepTitle: ['五方向自动采集', 'Five-view scan'],
    sweepGuide: ['以当前高位为起点，让镜头向下对准积木。起点拍一张，左、右、前、后各拍一张，每个方向拍完回到起点。仅用于点云预览。',
      'Start high with the camera aimed down at the blocks. Capture the start, left, right, front and back views, returning to the start after each side. Preview only.'],
    sweepPreview: ['预检五方向路线', 'Preview scan route'],
    sweepAck: ['我已核对路线和支架，夹爪空载，整个运动区域无人、无障碍，急停可用。',
      'I checked the route and mount. The gripper is empty, the entire motion area is clear of people and obstacles, and the emergency stop is accessible.'],
    sweepStart: ['确认移动真机并采集', 'Move real arm and scan'],
    sweepStop: ['停止运动和采集', 'Stop motion and scan'],
    sweepMerged: ['合并', 'Merged'], sweepCentre: ['起点', 'Start'], sweepLeft: ['左', 'Left'],
    sweepRight: ['右', 'Right'], sweepFront: ['前', 'Front'], sweepBack: ['后', 'Back'],
    sweepWaiting: ['正在检查桌面、关节限位和整条路线。真机不会移动。', 'Checking table, joint limits and path. The arm will not move.'],
    sweepReady: ['请在 45 秒内核对并确认。单帧深度无法排除遮挡和视野外障碍。', 'Review within 45 s. A single view cannot rule out hidden or off-camera obstacles.'],
    sweepLock: ['可先预检。执行需使能真机、允许网页控制、退出重力补偿和示教，并保持关节、夹爪和相机反馈正常。',
      'Preview is available. Enable the arm and web control, end hand guidance and teaching, and check joint, gripper and camera feedback.'],
    sweepTravel: ['正在换向', 'Moving to view'], sweepSettle: ['等待停稳', 'Settling'],
    sweepReturn: ['正在返回起点', 'Returning to start'], sweepCapture: ['正在采集', 'Capturing'],
    sweepDone: ['五方向采集完成，已回到起点。可切换查看各方向。重影可能来自支架或关节误差。',
      'All views captured. Back at start. Select a view to compare. Mount or joint errors may cause ghosting.'],
    sweepStopped: ['已取消后续动作，不自动回位。请核对真机状态。', 'Remaining steps cancelled. No automatic return. Check the arm.'],
    sweepExpired: ['路线已过期，请重新预检。', 'Route expired. Preview again.'],
    sweepRoute: ['路线无效或超出预设范围，请重新预检。', 'Invalid or out-of-bounds route. Preview again.'],
    sweepUpgrade: ['当前相机节点不支持五方向采集，请重载新版相机节点。', 'Restart the updated camera node to use five-view scanning.'],
    sweep_view: ['请调整起点。让镜头高于基座安装面 28–70 cm，从水平向下俯约 50° 或更多，画面中心对准桌面工作区。', 'Adjust the start. Aim at the workspace from 28–70 cm above the base plane, about 50° or more below horizontal.'],
    sweepUnreachable: ['此起点无法到达全部观察位，请把观察位移向工作区中部再预检。', 'Some views are unreachable. Move the start towards the workspace centre and preview again.'],
    sweepFrame: ['未收到新的同步画面，请检查相机连接后重新预检。', 'No fresh synchronised frame. Check the camera and preview again.'],
    sweep_table: ['桌面倾角、高度或拟合误差超出扫描范围，请检查支架和桌面。', 'Table tilt, height or fit exceeds scan limits. Check the mount and table.'],
    sweep_obstacle: ['深度图中有高出桌面 100 mm 以上的未知区域。请检查遮挡或换观察位。', 'Unidentified depth above 100 mm. Check for obstructions or change the starting view.'],
    angleView: ['斜视', 'Oblique'], topView: ['俯视', 'Top'], sideView: ['侧视', 'Side'],
    enlarge: ['放大查看点云', 'Expand point cloud'], closeView: ['关闭', 'Close'],
    localHelp: ['拖动或按方向键旋转，滚轮缩放。切换视角可重置缩放。',
      'Drag or use arrow keys to rotate. Scroll to zoom. Choose a view to reset the zoom.'],
    local_table: ['没有同步关节反馈。当前为桌面局部点云，拖动可旋转。', 'No joint feedback. Drag to rotate the cloud in the local table frame.'],
    local_view: ['未找到稳定桌面，当前为相机点云。让桌面占据大部分画面后重新扫描。',
      'Camera cloud only. Aim at a broad, flat part of the table and rescan.'],
    outside_workspace: ['桌面偏离机械臂工作区。当前显示局部点云，请检查视角和支架位置。',
      'Table outside the workspace. Local cloud only. Check the view and bracket.'],
    sceneView: ['三维显示', '3D view'], surface: ['可见表面与拟合物块', 'Surface and fitted parts'],
    points: ['实测彩色点云', 'Coloured point cloud'],
    sceneTip: ['让相机看清桌面与物块，静止后扫描。仅更新三维场景，不会移动机械臂。',
      'Keep the table and parts in view. Scan while stationary. This only updates the 3D scene.'],
    sceneSelect: ['选择物块后核对自动填入的尺寸与位置，再预览抓取。', 'Select a part and check its measured dimensions and position before previewing.'],
    depthBlocks: ['物块与抓取', 'Parts and pick'], depthParts: ['三维物块', 'Measured parts'],
    depthAlt: ['彩色点云对应的物块编号', 'Numbered parts from the RGB-D scan'],
    depthBusy: ['正在对齐彩色与深度图，拟合桌面…', 'Building the coloured cloud and fitting the table…'],
    depthWait: ['等待相机首帧，画面就绪后自动扫描…', 'Waiting for a camera frame to start the scan…'],
    depth_required: ['请选择支持深度的 D435 或 D435i。', 'Choose an RGB-D D435 or D435i.'],
    depth_open: ['无法打开 RGB-D 相机。检查 USB 连接、权限，以及设备是否被占用。', 'Cannot open RGB-D camera. Check USB access, permissions and competing apps.'],
    depth_busy: ['已识别 RGB-D 相机，但设备被占用。请在其他程序中结束采集，保持相机窗口开启即可自动重试。',
      'RGB-D camera detected but busy. Stop capture in the other app and keep the camera view open to retry automatically.'],
    depth_serial: ['无法匹配相机序列号，请检查 USB 连接。', 'Cannot match the serial number. Check the USB connection.'],
    depth_sdk: ['ROS 主机缺少 RealSense SDK，请在项目环境安装 pyrealsense2。', 'Install pyrealsense2 in the project environment on the ROS host.'],
    depth_frame: ['没有配对的深度帧。请检查相机后重新扫描。', 'No paired depth frame. Check the camera and rescan.'],
    depth_sync: ['彩色与深度帧不同步或已过期。请检查 USB 连接。', 'Colour and depth are stale or out of sync. Check USB.'],
    depth_lens: ['相机内参与标定不匹配，请核对相机和分辨率。', 'Lens parameters differ from calibration. Check camera and resolution.'],
    depth_sparse: ['有效深度不足。请调整拍摄距离，避开反光或遮挡。', 'Too little valid depth. Adjust distance and avoid glare or occlusion.'],
    depth_plane: ['无法稳定拟合桌面，请露出更多平坦桌面。', 'Cannot fit a stable table. Expose more flat surface.'],
    depth_table: ['实测桌面与标定不符，请检查安装位置和桌面高度，重新标定。', 'The measured table differs from calibration. Check mount and table height, then recalibrate.'],
    depth_top: ['有物体顶面不完整或形状不明确。请分开物块，移开遮挡。', 'A top surface is incomplete or ambiguous. Separate the parts and remove obstructions.'],
    depth_missing: ['彩色区域缺少对应深度。请调整角度或距离后重新扫描。', 'A coloured region lacks matching depth. Adjust the view and rescan.'],
    depth_outline: ['实测形状与彩色轮廓不符。检查遮挡和深度缺口后重新扫描。', 'The 3D fit differs from the colour outline. Check for occlusion or missing depth.'],
    depth_size: ['扫描尺寸与设置不一致。请检查物块、尺寸和收纳位。', 'Measured size differs from settings. Check the part, dimensions and slot.'],
    depth_ambiguous: ['同色同形的两种尺寸太接近。相同规格请填写相同尺寸，不同规格请分批收纳。',
      'Two same-colour sizes overlap. Use identical dimensions for identical parts, or store them in separate batches.'],
    depth_slot: ['无法从深度图确认收纳位为空且平坦。请移开障碍或调整观察位。', 'Cannot verify a clear, flat destination. Check for obstacles or adjust the view.'],
    title: ['手眼标定', 'Hand-eye calibration'], board: ['打印 A4 棋盘格 ↗', 'Print A4 board ↗'],
    check: ['检查棋盘', 'Check board'], sample: ['采集一组', 'Capture sample'],
    gravityStart: ['重力补偿采集', 'Capture with gravity compensation'],
    gravityStop: ['停止重力补偿', 'Stop gravity compensation'],
    gravityStarting: ['正在开启重力补偿…', 'Starting gravity compensation…'],
    gravityStopping: ['正在停止重力补偿…', 'Stopping gravity compensation…'],
    gravityReady: ['托稳手臂，夹爪空载，手指远离夹点。开启后按空格采集。',
      'Support the arm, empty the gripper and keep fingers clear. Press Space to capture after starting.'],
    gravityLock: ['先在「控制」页使能真机，打开「允许网页控制 RS 真机」。',
      'Enable the arm and allow hardware control in the Control tab.'],
    gravityWait: ['等待真机空闲、关节反馈和相机画面。', 'Waiting for an idle arm, joint feedback and a live camera.'],
    gravityOther: ['请先结束示教或遥操作。', 'End teaching or teleoperation first.'],
    gravityOn: ['重力补偿已开启。每次停稳半秒，按一次空格采集一组。',
      'Gravity compensation is on. Hold still for half a second, then press Space once per sample.'],
    gravityPaused: ['重力补偿仍开启。空格采集已暂停，请检查控制锁、反馈和相机连接。',
      'Gravity compensation is still on. Space is paused. Check control permission, feedback and the camera.'],
    gravityReview: ['重力补偿仍开启。空格已暂停，请用新姿态复核，或停止重力补偿。',
      'Gravity compensation is still on. Space is paused. Verify from a new pose or stop compensation.'],
    gravityOff: ['已停止重力补偿，保持当前位置。', 'Gravity compensation stopped. Holding the current position.'],
    gravityFailed: ['未确认模式切换。请托稳手臂，在「控制」页核对重力补偿状态。',
      'Mode change unconfirmed. Support the arm and check gravity compensation in Control.'],
    gravityLost: ['控制器已断开，无法确认重力补偿是否停止。请托稳手臂，重连后核对状态。',
      'Controller disconnected. Compensation may still be on. Support the arm and check after reconnecting.'],
    space: ['空格', 'Space'],
    undo: ['撤销上一组', 'Undo last'], solve: ['计算标定', 'Calibrate'],
    reset: ['清空采样', 'Clear samples'], verify: ['复核并保存', 'Verify and save'],
    status: ['读取标定', 'Load calibration'], export: ['导出参数', 'Export JSON'],
    instructions: ['按 100% 打印，核对 100 mm 校验线。把棋盘平贴在抓取桌面，全程固定。',
      'Print at 100%. Check the 100 mm line. Secure the board flat on the picking surface.'],
    square: ['格长 (mm)', 'Square (mm)'], backing: ['板面离桌 (mm)', 'Board thickness (mm)'],
    sampleTip: ['保持全部角点可见，改变腕部的俯仰、侧倾和距离。每次静止半秒后采样。',
      'Keep all corners visible. Vary pitch, roll and distance. Hold still for half a second before each capture.'],
    verifyTip: ['保持棋盘不动，换到未采过的角度再拍一张。通过复核后才会替换已保存的标定。',
      'Keep the board fixed. Verify from a new angle. Only a successful check replaces the saved calibration.'],
    blocks: ['腕部识别与抓取', 'Wrist detection and pick'], color: ['物块颜色', 'Colour'],
    red: ['红色', 'Red'], blue: ['蓝色', 'Blue'], yellow: ['黄色', 'Yellow'],
    green: ['绿色', 'Green'], orange: ['橙色', 'Orange'], purple: ['紫色', 'Purple'],
    shape: ['物块形状', 'Shape'], cylinder: ['圆柱体', 'Cylinder'], box: ['方块 / 长方体', 'Cube / box'],
    length: ['长 (mm)', 'Length (mm)'], width: ['宽 (mm)', 'Width (mm)'], diameter: ['直径 (mm)', 'Diameter (mm)'],
    height: ['高 (mm)', 'Height (mm)'], target: ['目标编号', 'Target'],
    sizeTip: ['按实物测量，长边填在前。每种颜色分别保存。物块须单色、直立、无遮挡。',
      'Measure the actual object, longest side first. Sizes are saved per colour. Use upright, unobstructed, solid-colour parts.'],
    depthSizeTip: ['点选扫描结果可填入估算尺寸。请核对实物，修改尺寸后点「识别物块」重新测量。',
      'Select a scanned part to fill in the estimated dimensions. Check them against the part. After editing, select Detect to measure again.'],
    detect: ['识别物块', 'Detect'], plan: ['预览抓取', 'Preview pick'],
    ack: ['已核对尺寸和落点，夹爪为空，路径无人且无障碍，物块静止，急停可用。',
      'I checked the size and position. The gripper is empty, the area is clear, the part is stationary and the emergency stop is accessible.'],
    above: ['只到上方', 'Approach only'], pick: ['确认抓取并抬起', 'Pick and lift'], stop: ['停止抓取', 'Stop pick'],
    ready: ['已标定', 'Calibrated'], draft: ['待复核', 'Verify'], empty: ['未标定', 'Not calibrated'],
    sampling: ['采集中', 'Sampling'], detected: ['已识别', 'Detected'], planned: ['待确认', 'Review'],
    reuse: ['已读取标定。更换相机、支架、焦距、工具或桌面后，请重新采集。',
      'Calibration loaded. Recalibrate after changing the camera, mount, focus, tool or table.'],
    offline: ['连接 RS 后选择外接 USB 相机。', 'Connect to RS and select an external USB camera.'],
    camera: ['请在抓取图像源选择外接 USB 相机。', 'Select an external USB camera for picking.'],
    frame: ['请显示相机窗口，等待实时画面后重试。', 'Show the camera window and wait for a live frame.'],
    no_joints: ['此步骤需要实时关节反馈。仅连接相机时可检查棋盘，固定俯拍还可手动标定和扫描。', 'This step requires live joint feedback. With just the camera, check the board or calibrate and scan with a fixed camera.'],
    moving: ['腕部还在移动，静止半秒后再试。', 'Wrist moving. Hold still for half a second.'],
    sync: ['图像与关节时间未对齐。等机械臂稳定后重试。', 'Image and joint times differ. Wait until the arm is still.'],
    badBoard: ['格长需为 15–22 mm，板面离桌需为 0–40 mm。', 'Use a 15–22 mm square and a board height of 0–40 mm.'],
    no_board: ['未找齐 9 × 6 个内角点。请让棋盘完整、清晰地出现在画面中，避开遮挡、强逆光和反光。',
      'Could not find all 9 × 6 inner corners. Keep the whole board visible and in focus. Avoid glare and strong backlighting.'],
    small_board: ['棋盘过小或贴近画面边缘，请调整距离。', 'Move the board image away from the edge or fill more of the frame.'],
    contrast: ['棋盘对比度低，检查反光和对焦。', 'Low contrast. Check reflections and focus.'],
    duplicate: ['姿态重复，请换个角度或距离。', 'Duplicate pose. Change angle or distance.'],
    angles: ['角度变化不足。分别左右侧倾、前后俯仰，再补采几组。', 'Vary roll and pitch in both directions. Capture more views.'],
    coverage: ['棋盘覆盖范围不足，请让角点分布到画面的不同区域。', 'Collect more views spanning the image.'],
    samples: ['至少采集 12 组不同姿态。', 'Collect at least 12 distinct poses.'],
    samples_io: ['无法读写采样文件。请检查 ROS 主机的磁盘空间和目录权限，再点「读取标定」核对进度。',
      'Cannot read or write samples. Check disk space and permissions on the ROS host, then select Load calibration.'],
    samples_invalid: ['采样文件损坏或与当前模型不符，已保留原文件。请核对文件，或点「清空采样」重新开始。',
      'The sample file is invalid or incompatible. It has been preserved. Check the file or select Clear samples to start over.'],
    samples_changed: ['采样已在其他页面更新。请点「读取标定」核对进度后再操作。',
      'Samples changed in another page. Select Load calibration to review them before continuing.'],
    autosaved: ['本组已自动保存。保持棋盘不动，换一个腕部姿态。', 'Sample saved automatically. Keep the board fixed and change the wrist pose.'],
    restored: ['已恢复上次采样。棋盘、底座和相机安装位置未变时可继续，否则请清空采样。',
      'Samples restored. Continue only if the board, base and camera mount are unchanged. Otherwise clear the samples.'],
    samples_paused: ['等待重连', 'Disconnected'],
    samples_offline: ['连接已断开，采样已保存在 ROS 主机。重连同一台相机后可继续。', 'Disconnected. Samples are saved on the ROS host. Reconnect the same camera to continue.'],
    full: ['已达 36 组。请计算标定或撤销部分样本。', '36 samples reached. Calibrate or undo some samples.'],
    board_changed: ['相机分辨率或棋盘设置已变，清空采样后重试。', 'Resolution or board settings changed. Clear samples and retry.'],
    intrinsic: ['镜头参数异常，请检查格长、对焦和采样角度。', 'Invalid intrinsics. Check square size, focus and view angles.'],
    extrinsic: ['相机安装位姿异常，请检查固定方式和采样姿态。', 'Invalid camera pose. Check mounting and sample poses.'],
    table: ['桌面偏离水平或高度异常。检查底座、棋盘和板厚。', 'Check table level, board thickness and robot base.'],
    reprojection: ['重投影误差过大，请固定焦距并重新采样。', 'Excessive reprojection error. Lock focus and repeat.'],
    consistency: ['不同姿态测得的棋盘位置不一致。检查固定和格长，重新采样。', 'Inconsistent board poses. Check mounting and square size.'],
    verification: ['复核误差过大，未保存。检查棋盘是否移动，补采或重新标定。', 'Verification failed. Nothing saved. Check the board and capture more views.'],
    board_shift: ['新旧姿态的棋盘位置冲突，本组未加入。检查棋盘、底座和支架，若有移动请重新开始。',
      'Board positions disagree. View not added. Check the board, base and mount. Start a new set if anything moved.'],
    unstable: ['逐组交叉验证未通过。检查固定情况，补采不同俯仰和侧倾的姿态。',
      'Leave-one-out checks failed. Check the mount and add views at different pitch and roll angles.'],
    profile: ['已存标定与当前设备或模型不符，请重新标定。', 'Saved calibration is incompatible. Recalibrate.'],
    unverified: ['先完成相机标定和复核。', 'Calibrate and verify the camera first.'],
    dimensions: ['请输入实测尺寸。长 ≥ 宽，长 ≤ 130 mm，宽或直径 16–78 mm，高 20–90 mm。', 'Length ≥ width, length ≤ 130 mm, width or diameter 16–78 mm, height 20–90 mm.'],
    look_down: ['请让相机朝下观察桌面。', 'Aim the camera down at the table.'],
    resolution: ['分辨率与标定时不同，请恢复设置或重新标定。', 'Resolution changed. Restore settings or recalibrate.'],
    expired: ['识别结果已失效，请重新识别。', 'Observation expired. Detect again.'],
    shift: ['物块已移动或被遮挡，请重新识别。', 'Part moved or is occluded. Detect again.'],
    moved: ['机械臂已离开预览姿态，请重新识别。', 'Arm moved since preview. Detect again.'],
    unreachable: ['接近或下探不可达。将物块放到工作区中部，再识别。', 'No reachable path. Move the block towards the middle of the workspace.'],
    workspace: ['物块超出抓取范围。', 'Part outside the picking area.'],
    collision: ['路径存在机械臂自碰撞，已拒绝。', 'Path rejected due to self-collision.'],
    clearance: ['路径离桌面过近。抬高观察姿态或更换物块位置。', 'Insufficient clearance. Raise the observation pose or move the part.'],
    limits: ['关节反馈超出模型限位。', 'Joint feedback outside model limits.'],
    processing: ['计算未完成，请检查相机节点日志与依赖。', 'Check camera node logs and dependencies.'],
    service: ['无法调用标定服务。请更新 ROS 工作区并重启相机和网页服务。', 'Calibration service unavailable. Rebuild the workspace and restart the camera and web services.'],
    checked: ['已找到 54 个内角点。检查不会添加样本。', '54 corners found. Check does not add a sample.'],
    legacy_samples: ['旧版相机节点只临时保存样本，刷新或断线会丢失进度。开始新一批采样前请重启相机节点。',
      'This camera node keeps samples in memory only. Refreshing or disconnecting loses progress. Restart the updated node before starting a new set.'],
    captured: ['本组只保存在旧版相机节点的内存中。刷新或断线会丢失进度。',
      'Sample held in memory only. Refreshing or disconnecting loses progress.'],
    saved: ['已复核并保存。移走棋盘，放入尺寸已知的物块。', 'Verified and saved. Replace the board with a measured part.'],
    none: ['没有匹配尺寸的完整物块。检查颜色、尺寸、光照和遮挡。', 'No complete matching object. Check colour, size, lighting and occlusion.'],
    found: ['已标出匹配的物块。核对快照后预览，预览不会移动机械臂。', 'Check the numbered snapshot. Preview does not move the arm.'],
    review: ['路径已计算。执行前会用新画面复核。抓取后保持夹持，不自动入仓。', 'A new image will be checked before motion. The arm holds after lifting.'],
    locked: ['执行需要真机在线、允许网页控制、已使能且退出示教或遥操作。', 'Execution requires live, enabled hardware, web control and no teaching or teleoperation.'],
    busy: ['处理中…', 'Working…'], idle: ['等待识别', 'Ready'], confirm: ['正在复核实时画面…', 'Checking live frame…'],
    opening: ['调整夹爪开口', 'Adjusting gripper'], approaching: ['移到物块上方', 'Approaching part'],
    descending: ['竖直下探', 'Descending'], closing: ['夹紧并检查开口反馈', 'Closing and checking gap'],
    lifting: ['抬起并检查夹持', 'Lifting and checking gap'],
    storeTitle: ['一句话收纳', 'Automatic storage'],
    viewTip: ['抬高空夹爪，让腕部相机同时看清物块和所有收纳位。静止半秒后记录实测姿态。',
      'Raise the empty gripper. Keep all parts and destinations in view. Hold still for half a second to record the measured pose.'],
    recordView: ['记录观察位', 'Teach observation pose'], replaceView: ['更新观察位', 'Update observation pose'],
    view: ['观察位', 'Observation'], viewSaved: ['已记录实测观察位。', 'Measured observation pose saved.'],
    live: ['抓取相机实时画面', 'Live pick camera'],
    low_view: ['观察位过低，请把夹爪抬高到桌面上方 105 mm 以上。', 'Raise the observation pose at least 105 mm above the table.'],
    slotTip: ['把夹爪中心移到空收纳位正上方。只记录中心 XY，放下高度按桌面和物块尺寸计算。每件物块需要一个独立空位。',
      'Centre the gripper over a free spot. Only XY is taught. Release height uses the table and part dimensions. Teach a separate slot for each part.'],
    editBlock: ['编辑物块', 'Edit part'], addSlot: ['记录收纳位', 'Teach storage slot'],
    removeSlot: ['移除', 'Remove'], removeConfirm: ['确认移除', 'Confirm removal'],
    slotSaved: ['已记录该规格的收纳位。', 'Storage slot and part dimensions saved.'],
    slotRemoved: ['已移除收纳位。', 'Slot removed.'],
    previewTip: ['回到观察位可先预检识别和路径。预检不会移动机械臂。', 'From the observation pose, preview detections and paths without moving.'],
    storePreview: ['预检收纳', 'Preview storage'], previewOK: ['预检通过。三维视图中实心为识别位置，半透明为收纳位。执行时会重新识别。',
      'Preview passed. Solid parts show measured positions, translucent ones show destinations. The arm will scan again.'],
    storeAck: ['允许一次返回观察位或自动收纳。我已核对尺寸和点位，夹爪为空，工作区无人、无障碍，急停可用。',
      'Allow one move to the observation pose or one storage run. I checked the slots and sizes. The gripper is empty, the area is clear and the emergency stop is accessible.'],
    returnView: ['返回观察位并预检', 'Move to observation and preview'],
    storeGuide: ['仅处理列表中的颜色和尺寸。真机将先去观察位，每放好一件就返回复核。请保持相机画面可见。',
      'Uses the sizes and colours listed above. The arm moves to the observation pose and returns after each placement. Keep the camera feed visible.'],
    goChat: ['去助手输入指令', 'Open command chat'], teachPending: ['待示教', 'Not taught'],
    armed: ['已允许一次真机操作，有效期 2 分钟。可先返回观察位，或去助手打开「允许控制真机」后发送「全部收纳」。',
      'One action allowed within 2 minutes. Move to the observation pose or enable “Allow real arm control” and send “store all blocks” in chat.'],
    disarmed: ['请先在「视觉 → 一句话收纳」核对并勾选本轮真机授权。', 'Review and allow one run under Vision → Automatic storage.'],
    no_observation: ['请先在「视觉 → 一句话收纳」记录观察位。', 'Teach an observation pose under Vision → Automatic storage.'],
    not_at_view: ['请先回到示教的观察位再预检。', 'Return to the taught observation pose to preview.'],
    no_slot: ['可用收纳位不足。请为每件物块分别记录同色空位。', 'Teach one free slot of the matching colour for each part.'],
    slot_view: ['观察位看不全此收纳位。请调整点位或重新记录观察位。', 'This slot is outside the observation view. Move the slot or reteach the observation pose.'],
    slot_close: ['收纳位间距不足，请给夹爪留出空间。', 'Slots are too close. Leave room for the gripper.'],
    slots_full: ['最多记录 8 个收纳位。', 'Up to 8 slots can be taught.'],
    slot_size: ['同色物块须使用相同形状和尺寸。更换尺寸前请移除该颜色的旧点位。', 'Use one shape and size per colour. Remove existing slots for that colour before changing size.'],
    slot_occupied: ['收纳位被占用或附近有其他物块，请检查。', 'A destination is occupied or obstructed. Check the table.'],
    parts_close: ['物块间距不足，无法让夹爪通过。', 'Parts are too close for the gripper.'],
    layout_changed: ['标定或点位已更改。请重新读取标定并核对点位。', 'Calibration or slots changed. Reload calibration and check the setup.'],
    layout_invalid: ['点位文件异常，请重新记录观察位和收纳位。', 'Invalid layout file. Reteach observation and storage positions.'],
    uncertain: ['有物块被遮挡、超出画面或尺寸不匹配，请检查桌面。', 'A part is clipped, obscured or the wrong size. Check the table.'],
    unknown_part: ['有未识别的物体或未匹配的颜色。请检查桌面和收纳位。', 'Unidentified object or unmatched colour. Check the table and storage slots.'],
    not_empty: ['请检查夹爪是否为空，先将开口调到比最宽物块大至少 6 mm。', 'Check the gripper is empty and open it at least 6 mm wider than the widest part.'],
    preparing: ['检查当前姿态和观察路径', 'Checking pose and observation path'],
    observing: ['前往观察位', 'Moving to observation pose'], scanning: ['识别桌面并规划抓放路径', 'Scanning and planning the pick and placement'],
    transferring: ['保持夹持，移到收纳位上方', 'Carrying to slot'], placing: ['竖直放下物块', 'Lowering into slot'],
    checking_drop: ['核对放置位和夹持反馈', 'Verifying release pose and grasp'], releasing: ['松开夹爪', 'Releasing part'],
    withdrawing: ['竖直退回', 'Withdrawing vertically'], returning: ['返回观察位', 'Returning to observation pose'],
    verifying: ['用新画面复核落点', 'Checking placement in a new image'],
    release_failed: ['无法确认物块已放到指定收纳位，已停止。请检查物块和夹爪。', 'Placement could not be verified. Stopped. Check the parts and gripper.'],
    already: ['画面中已识别的物块都在对应收纳位。', 'All recognised parts in view are already in their slots.'],
    stopped: ['已停止后续步骤，请检查机械臂和夹爪。', 'Sequence stopped. Check the arm and gripper.'],
    contact: ['开口反馈未确认夹持，已停止。请检查物块和夹爪。', 'Grip not confirmed by gap feedback. Check the part and gripper.'],
    position: ['关节未稳定到位，已停止后续动作。', 'Joints did not settle at the target. Sequence stopped.'],
    held: ['已完成抬升，夹爪开口符合预期。请从画面确认物块仍在夹爪中。', 'Lift complete. Gap is consistent with a grasp. Check the image to verify the part is held.'],
    reached: ['已到目标上方，未下探。', 'Approach complete. No descent.']
  };

  window.createWristVision = function ({ client, canMove, move, store, sweep, canSweep, stop, syncFeed, gravity, openTabletop = false }) {
    const $ = name => document.getElementById('he-' + name);
    const pane = document.getElementById('pane-vision');
    const tools = document.getElementById('pane-tools');
    const panel = document.getElementById('control-panel');
    const mobile = window.matchMedia('(max-width: 900px)');
    const english = () => window.rebotI18n?.getLang() === 'en';
    const text = key => (Object.hasOwn(words, key) ? words[key] : words.processing)[english() ? 1 : 0];
    const labels = [...pane.querySelectorAll('[data-he]')];
    const session = Array.from(crypto.getRandomValues(new Uint32Array(4))).join('-');
    const params = ['color', 'shape', 'width', 'height', 'length'];
    const anchors = ['ax', 'ay', 'bx', 'by', 'cx', 'cy'];
    const fixed = () => rgbd && $('mount').value === 'fixed';
    const nominal = () => rgbd && $('mount').value === 'urdf';
    const localCloud = depth => depth?.frame === 'table' || depth?.frame === 'camera' || depth?.frame === 'base';
    const reference = ['ref-x', 'ref-y'];
    const hasReference = () => reference.every(id => $(id).value !== '' && $(id).checkValidity());
    const info = (id, key, tone = '') => {
      const el = $(id);
      el.dataset.message = key;
      el.textContent = key ? text(key) : '';
      el.dataset.tone = tone;
    };
    const blockMessage = (key, tone) => info('message', key, tone);
    const millimetres = metres => (Math.abs(metres) < .00005 ? 0 : metres * 1000).toFixed(1);
    let topic = '', generation = 0, busy = false, executing = false, loaded = false;
    let calibration = {}, diagnostics = null, observation = null, expiry = 0;
    let gravityPending = '', gravityNotice = '', gravityHere = false;
    let rgbd = false, depthError = '', autoMount = true;
    let d435i = false, preferUrdf = openTabletop;
    let renderedDepth, depthLanguage, localView;
    let survey = null;
    const viewButtons = [...$('sweep-views').children];
    let lastFeedAt = -Infinity;
    let storing = false, storeResult = null, armedUntil = 0, armTimer = 0;
    let chatStopVisible = false, returning = false;
    let displayedLayout, displayedLanguage, snapshotTimer = 0;
    $('calibration').hidden = $('blocks').hidden = $('storage').hidden = false;
    const storageKey = () => 'rebotarm.wrist.sizes.' + new URL(client.url).origin + '.' + $('color').value;

    // On phones the main camera scrolls off screen before the teaching
    // controls. Reuse its decoded frame and its one existing ROS subscription.
    const needsFeed = () => Boolean(topic && (executing || (!panel.hidden &&
      (!pane.hidden || !tools.hidden))));
    function drawFeed(source) {
      lastFeedAt = source ? performance.now() : -Infinity;
      for (const name of ['view', 'chat']) {
        const canvas = $(name + '-live');
        const show = source && mobile.matches && topic && !panel.hidden &&
          (name === 'view' ? !pane.hidden && $('storage').open :
            !tools.hidden && !document.getElementById('llm-chat-container').hidden);
        canvas.hidden = !show;
        if (!show) continue;
        const height = Math.round(360 * source.height/source.width);
        if (canvas.width !== 360 || canvas.height !== height) {
          canvas.width = 360;
          canvas.height = height;
        }
        canvas.getContext('2d').drawImage(source, 0, 0, 360, height);
      }
    }

    function restoreSize() {
      let values;
      try { values = JSON.parse(localStorage.getItem(storageKey())); } catch {}
      for (const name of params.slice(1)) $(name).value = values?.[name] ?? (name === 'shape' ? 'box' : '');
    }

    function formatResult(profile) {
      if (!profile) return '';
      const m = profile.metrics;
      const z = profile.base_board[2][3] + profile.board_height_mm / (1000 * profile.base_board[2][2]);
      return [profile.size.join(' × ') + ' · ' + m.count + (english() ? ' views' : ' 组'),
        (english() ? 'Reprojection ' : '重投影 ') + m.rms_px.toFixed(2) + ' px',
        (english() ? 'Table Z  ' : '桌面 Z  ') + millimetres(z) + ' mm',
        formatChecks(m)].filter(Boolean).join('\n');
    }

    function formatChecks(m) {
      if (!m) return '';
      const lines = [];
      const tr = (zh, en) => english() ? en : zh;
      if (m.lens_source === 'sdk') lines.push(tr('相机出厂内参 · 已锁定', 'SDK colour intrinsics · locked'));
      if (Number.isFinite(m.tilt_deg)) lines.push(tr('桌面倾角 ', 'Tilt ') + m.tilt_deg.toFixed(2) + '° / 2°');
      if (Number.isFinite(m.max_mm) && Number.isFinite(m.fit_px) && m.worst_mm && m.worst_fit) lines.push(
        tr('最大偏差 ', 'Max error ') + m.max_mm.toFixed(2) + ' / 6 mm  ·  #' + m.worst_mm,
        tr('联合拟合 ', 'Joint fit ') + m.fit_px.toFixed(2) + ' / 2.5 px  ·  #' + m.worst_fit);
      if (Number.isFinite(m.loo_max_mm) && Number.isFinite(m.loo_median_mm)) lines.push(tr('留一验证最大偏差 ', 'Max held-out error ') +
        m.loo_max_mm.toFixed(2) + ' / 6 mm  ·  #' + m.loo_worst,
        tr('留一验证中位数 ', 'Held-out median ') + m.loo_median_mm.toFixed(2) + ' / 4 mm');
      if (Number.isFinite(m.verify_mm) && Number.isFinite(m.verify_px)) lines.push(
        tr('复核偏差 ', 'Verification ') + m.verify_mm.toFixed(2) + ' / 4 mm',
        tr('复核重投影 ', 'Reprojection ') + m.verify_px.toFixed(2) + ' / 1 px');
      if (Number.isFinite(m.nearest_deg)) {
        const range = calibration.coverage?.pitch_deg;
        lines.push(tr('距最近采样姿态 ', 'Nearest orientation ') + m.nearest_deg.toFixed(1) + '°');
        if (range && (m.pitch_deg < range[0] || m.pitch_deg > range[1])) {
          lines.push(tr('当前俯仰超出采样范围 ', 'Pitch outside sampled range ') + m.pitch_deg.toFixed(1) + '°');
        }
      }
      if (Number.isFinite(m.change_mm)) lines.push(
        tr('相对第 ' + m.reference + ' 组，棋盘中心变化 ', 'Board shift from #' + m.reference + '  ') +
        m.change_mm.toFixed(1) + ' mm');
      return lines.join('\n');
    }

    function formatCoverage(c) {
      if (!c) return '';
      const pitch = c.pitch_deg.map(v => v.toFixed(1) + '°').join(' – ');
      const span = c.image_pct.map(v => v.toFixed(0) + '%').join(' × ');
      const summary = (english() ? 'Pitch ' : '俯仰 ') + pitch + (english() ? ' · Image ' : ' · 画面 ') + span +
        (english() ? ' · Second axis ' : ' · 第二旋转轴离散度 ') + c.axis_deg.toFixed(1) + '°';
      if (calibration.count < 3) return summary;
      if (c.axis_deg <= 5) return summary + (english() ?
        ' · Vary both pitch and roll.' : ' · 下一组尝试同时改变俯仰和侧倾。');
      if (Math.min(...c.image_pct) <= 48) return summary + (english() ?
        ' · Frame the fixed board closer to the image edges.' : ' · 保持棋盘固定，调整视角让角点覆盖更多画面。');
      return summary;
    }

    function selected() { return observation?.targets?.[Number($('target').value) || 0]; }

    function formatPose(item, plan) {
      if (!item) return '';
      const pos = [item.x, item.y, item.z].map(millimetres).join(' / ');
      const lines = ['#' + item.number + '   ' + (english() ? 'Base XYZ  ' : '基座 XYZ  ') + pos + ' mm',
        (english() ? 'Yaw ' : '朝向 ') + (item.yaw*180/Math.PI).toFixed(1) + '°   ·   ' +
        (Number.isFinite(item.top_mm) ? (english() ? 'Top σ ' : '顶面波动 ') + item.top_mm.toFixed(2) + ' mm' :
          (english() ? 'Fit ' : '轮廓误差 ') + item.fit_px.toFixed(1) + ' px')];
      if (plan) lines.push('TCP Z  ' + [plan.above_z, plan.grasp_z, plan.lift_z].map(millimetres).join(' → ') + ' mm',
        (english() ? 'Open ' : '预张开 ') + millimetres(plan.open_m) + ' mm   ·   ' +
        (english() ? 'Part ' : '夹持宽度 ') + millimetres(plan.width_m) + ' mm');
      return lines.join('\n');
    }

    function quickCaptureReady(state) {
      return !nominal() && state.capture && !gravityPending && gravityNotice !== 'gravityFailed' &&
        client.connected && topic && loaded && !fixed() && !depthError &&
        !calibration.samples_invalid && !calibration.draft && calibration.count < 36;
    }

    function refreshTabletopEntry() {
      refreshSweepLock();
      const link = document.getElementById('tabletop-link');
      link.hidden = openTabletop || client.connected;
      $('urdf-entry').hidden = !link.hidden || nominal();
      $('urdf-start').disabled = !client.connected || !d435i || !!depthError || $('mount').disabled;
      const hint = !client.connected ? 'urdfConnect' : !d435i ? 'urdfSelect' :
        depthError || (!busy && $('mount').disabled ? 'urdfGravity' : '');
      if ($('urdf-hint').textContent !== (hint ? text(hint) : '')) info('urdf-hint', hint);
    }

    function refreshGravity() {
      if (!gravity) return refreshTabletopEntry();
      const state = gravity.state();
      const button = $('gravity');
      const active = state.active;
      if (!active && !gravityPending) gravityHere = false;
      if (gravityNotice === 'gravityOff' && (active || !state.enabled)) gravityNotice = '';
      const shortcut = quickCaptureReady(state);
      $('gravity-row').hidden = fixed() || nominal();
      $('mount').disabled = busy || !!gravityPending || gravityHere || (active && !nominal() && !fixed());
      refreshTabletopEntry();
      button.disabled = !!gravityPending || fixed() || nominal() || (active ? !state.stop :
        busy || !loaded || !topic || !!depthError || !!calibration.samples_invalid || !state.start);
      button.setAttribute('aria-pressed', String(active));
      const label = text(gravityPending || (active ? 'gravityStop' : 'gravityStart'));
      if (button.textContent !== label) button.textContent = label;
      $('space').hidden = !shortcut;
      if (shortcut) $('sample').setAttribute('aria-keyshortcuts', 'Space');
      else $('sample').removeAttribute('aria-keyshortcuts');
      let hint = '';
      if (gravityPending) hint = gravityPending;
      else if (!client.connected) hint = gravityNotice === 'gravityLost' ? gravityNotice : '';
      else if (gravityNotice === 'gravityFailed') hint = gravityNotice;
      else if (state.occupied) hint = 'gravityOther';
      else if (active) {
        hint = shortcut ? 'gravityOn' : calibration.draft ? 'gravityReview' :
          calibration.count >= 36 ? 'full' : 'gravityPaused';
      } else if (gravityNotice) hint = gravityNotice;
      else if (state.locked) hint = 'gravityLock';
      else hint = button.disabled ? 'gravityWait' : 'gravityReady';
      const tone = hint === 'gravityOn' || hint === 'gravityOff' ? 'ok' :
        active || ['gravityLost', 'gravityFailed'].includes(hint) ? 'warn' : '';
      if ($('gravity-hint').textContent !== (hint ? text(hint) : '')) info('gravity-hint', hint, tone);
    }

    async function toggleGravity(event) {
      if (!gravity || gravityPending || event.detail > 1 || $('gravity').disabled || fixed()) return;
      const { active } = gravity.state();
      // A status change between rendering and the click must not invert the requested mode.
      if ($('gravity').getAttribute('aria-pressed') !== String(active)) return refreshGravity();
      const start = !active;
      if (start && (busy || !loaded || !topic || depthError || calibration.samples_invalid)) return;
      disarm();
      invalidate();
      clearStorageResult();
      const socket = client.socket;
      // The ROS guard checks control ownership synchronously, before we hold it while pending.
      const request = gravity.change(start);
      gravityPending = start ? 'gravityStarting' : 'gravityStopping';
      gravityNotice = '';
      render();
      try {
        const confirmed = await request;
        if (client.socket !== socket || !client.connected) return;
        if (confirmed) gravityHere = start;
        gravityNotice = !confirmed ? 'gravityFailed' : start ? '' : 'gravityOff';
      } catch {
        if (client.socket === socket && client.connected) gravityNotice = 'gravityFailed';
      } finally {
        gravityPending = '';
        render();
        if (gravityHere && !$('space').hidden && [document.body, $('gravity')].includes(document.activeElement)) {
          $('sample').focus({ preventScroll: true });
        }
      }
    }

    $('gravity').addEventListener('click', toggleGravity);
    document.addEventListener('keydown', event => {
      if (!gravity || event.defaultPrevented) return;
      const target = event.target;
      const toggle = target === $('gravity');
      const sample = target === $('sample');
      if (event.repeat && event.key === 'Enter' && (toggle || sample)) return event.preventDefault();
      if (event.code !== 'Space' && event.key !== ' ') return;
      const state = gravity.state();
      // A quick service rejection can leave focus on the toggle. Space must
      // never issue a mode change, including a retry after a failed start.
      if (toggle || (sample && state.active)) event.preventDefault();
      if (event.isComposing || event.ctrlKey || event.altKey || event.metaKey || event.shiftKey ||
          document.hidden || panel.hidden || pane.hidden || !$('calibration').open ||
          $('calibration').closest('[hidden], [inert]') || document.querySelector('dialog[open]') ||
          !quickCaptureReady(state)) return;
      // Clicking back into Vision leaves focus on the already-selected tab.
      const visionTab = target.matches?.('#tab-vision[aria-selected="true"]');
      if (!sample && !toggle && !visionTab && (target.isContentEditable ||
          target.closest?.('input, textarea, select, button, summary, a, [role="button"], [role="textbox"]'))) return;
      event.preventDefault();
      if (!event.repeat && !busy && !$('sample').disabled) void run('sample');
    });

    function render() {
      const { draft, saved, count = 0 } = calibration;
      const available = Boolean(client.connected && topic);
      const ready = Boolean(saved && count === 0 && !draft && !calibration.samples_invalid);
      const urdf = nominal();
      const canScan = ready || (urdf && loaded && calibration.nominal);
      const waiting = !available || busy || !!depthError;
      const plan = observation?.plan;
      const overhead = fixed();
      $('mount-row').hidden = !rgbd;
      $('calibration').hidden = $('storage').hidden = urdf;
      refreshGravity();
      $('fixed').hidden = !overhead;
      if (overhead && $('fixed').previousElementSibling !== $('board-image')) $('fixed').before($('board-image'));
      if (!overhead && $('cal-message').nextElementSibling !== $('board-image')) $('cal-message').after($('board-image'));
      $('title').textContent = text(overhead ? 'fixedTitle' : 'title');
      $('blocks-title').textContent = text(rgbd ? 'depthBlocks' : 'blocks');
      $('size-tip').textContent = text(rgbd ? 'depthSizeTip' : 'sizeTip');
      $('view-tip').textContent = text(overhead ? 'fixedView' : 'viewTip');
      for (const id of ['table-z', ...anchors]) $(id).disabled = busy || !!draft;
      for (const key of ['a', 'b', 'c']) {
        $('read-' + key).disabled = waiting || !!draft;
        $('read-' + key).setAttribute('aria-label', key.toUpperCase() + ' · ' + text('readTCP'));
      }
      $('badge').textContent = text(calibration.paused ? 'samples_paused' :
        draft ? 'draft' : ready ? 'ready' : count ? 'sampling' : 'empty');
      $('badge').classList.toggle('online', ready);
      $('guide').textContent = calibration.paused ? '' : text(overhead ? draft ? 'fixedVerify' : 'fixedSolve' :
        draft ? 'verifyTip' : ready ? 'reuse' : 'sampleTip');
      $('progress').parentElement.hidden = ready || overhead;
      $('coverage').textContent = count && !overhead ? formatCoverage(calibration.coverage) : '';
      const detail = formatChecks(diagnostics);
      $('diagnostics').hidden = !detail;
      $('diagnostics').textContent = detail;
      $('progress').value = count;
      $('count').textContent = count <= 12 ? count + ' / 12' : count + (english() ? ' views' : ' 组');
      $('result').hidden = !draft && !ready;
      $('result').textContent = formatResult(draft || (ready && saved));
      $('square').disabled = $('backing').disabled = busy || !!count || !!draft;
      $('sample').hidden = $('undo').hidden = overhead;
      $('sample').disabled = waiting || !!gravityPending || count >= 36 || !!calibration.samples_invalid;
      $('check').disabled = $('status').disabled = waiting;
      $('undo').disabled = waiting || !count;
      $('reset').disabled = waiting || !(count || draft || calibration.samples_invalid);
      $('solve').disabled = waiting || (!overhead && count < 12) || !!draft;
      $('verify').hidden = !draft;
      $('verify').disabled = waiting;
      $('sample').classList.toggle('primary-btn', count < 12 && !ready);
      $('solve').classList.toggle('primary-btn', (overhead || count >= 12) && !draft);
      $('export').disabled = !ready || busy;
      $('state').textContent = text(busy ? 'busy' : !canScan ? 'empty' :
        plan ? 'planned' : selected() ? 'detected' : 'idle');
      const cylinder = $('shape').value === 'cylinder';
      $('length-row').hidden = cylinder;
      $('width-label').textContent = text(cylinder ? 'diameter' : 'width');
      for (const key of params) $(key).disabled = busy;
      $('target-row').hidden = rgbd || !(observation?.targets.length > 1);
      $('target').disabled = busy;
      $('detect').disabled = waiting || !canScan;
      $('plan').disabled = waiting || !canScan || !selected() || !!plan || !!observation?.depth?.issues.length;
      $('pose').hidden = !selected();
      $('pose').textContent = formatPose(selected(), plan);
      $('review').hidden = !plan || executing;
      $('reference').hidden = !urdf;
      for (const id of reference) $(id).disabled = busy || !urdf || !plan;
      $('above').disabled = $('pick').disabled = waiting || !$('ack').checked || !plan || (urdf && !hasReference());
      $('stop').hidden = !executing || storing || !!survey;
      renderDepth(waiting, canScan);
      renderStorage(waiting, ready);
    }

    function applyMeasurement() {
      if (!observation?.fromScene || !selected()) return;
      const item = selected();
      for (const id of params) $(id).value = item[['color', 'shape'].includes(id) ? id : id + '_mm'];
    }

    function renderDepth(waiting, ready) {
      renderSweep(waiting, ready);
      $('depth').hidden = !rgbd;
      if (!rgbd) return;
      const depth = observation?.depth;
      const local = localCloud(depth);
      $('local').hidden = !local;
      $('enlarge').disabled = !!survey && busy;
      $('depth-style').parentElement.hidden = local;
      $('depth-title').textContent = text(nominal() ? 'urdfTitle' : 'sceneTitle');
      $('depth-badge').textContent = nominal() ? 'RGB-D · URDF' : 'RGB-D · ' + text(fixed() ? 'fixed' : 'wrist');
      $('depth-badge').classList.toggle('online', !!depth && !depth.preview_only);
      $('depth-guide').textContent = text(nominal() ? 'urdfTip' : !ready ? 'unverified' : 'sceneTip');
      $('scan').disabled = waiting || !ready;
      $('clear').disabled = busy || !(depth || storeResult?.depth);
      $('depth-data').hidden = !depth;
      $('depth-plan').hidden = !depth || !!observation?.plan || !selected();
      $('depth-plan').disabled = $('plan').disabled;
      if (depthError) info('depth-message', depthError, 'warn');
      if (!depth) return;
      $('depth-image').alt = text('depthAlt');
      $('depth-parts').setAttribute('aria-label', text('depthParts'));
      if (renderedDepth !== depth || depthLanguage !== english()) {
        if (local && renderedDepth !== depth) {
          localView ??= window.createLocalTableView($('local-cloud'));
          localView.update(depth.cloud);
          localView.preset(depth.frame === 'camera' ? 'side' : 'angle');
        }
        renderedDepth = depth;
        depthLanguage = english();
        const count = depth.cloud.count.toLocaleString(english() ? 'en' : 'zh-CN');
        const stats = [depth.merged ? (english() ? depth.merged + ' views · ' + count + ' points' :
          depth.merged + ' 个视角合并 · ' + count + ' 个点') :
          english() ? count + ' points · Valid depth ' + depth.coverage + '%' :
          count + ' 个点 · 有效深度 ' + depth.coverage + '%'];
        if (depth.merged) {
          const tilts = survey.views.map(d => d.tilt_deg);
          stats.push((english() ? 'Table tilt ' : '各方向桌面倾角 ') +
            Math.min(...tilts) + '° – ' + Math.max(...tilts) + '°');
        }
        if (Number.isFinite(depth.rms_mm)) stats.push((english() ? 'Table RMS ' : '桌面拟合误差 ') + depth.rms_mm + ' mm');
        if (Number.isFinite(depth.tilt_deg)) stats.push((english() ? 'Table tilt ' : '桌面倾角 ') +
          depth.tilt_deg + '°  ·  Z ' + depth.table_mm + ' mm');
        if (depth.preview_only) stats.push(text('previewOnly'));
        $('depth-stats').textContent = stats.join('\n');
        $('depth-parts').replaceChildren(...observation.targets.map((item, i) => {
          const btn = document.createElement('button');
          btn.type = 'button';
          btn.dataset.color = item.color;
          const body = document.createElement('span');
          body.textContent = '#' + item.number + '  ' + describePart(item);
          const xyz = document.createElement('small');
          xyz.textContent = 'XYZ  ' + [item.x, item.y, item.z].map(millimetres).join(' / ') + ' mm';
          body.append(xyz);
          btn.append(body);
          btn.addEventListener('click', () => {
            if (busy || observation?.plan) return;
            $('target').value = String(i);
            applyMeasurement();
            showTarget();
            render();
          });
          return btn;
        }));
      }
      Array.from($('depth-parts').children).forEach((btn, i) => {
        btn.disabled = busy || !!observation.plan;
        btn.setAttribute('aria-pressed', String(observation.targets[i] === selected()));
      });
    }

    function armed() {
      return $('store-arm').checked && performance.now() < armedUntil;
    }

    function disarm() {
      clearTimeout(armTimer);
      armedUntil = 0;
      $('store-arm').checked = false;
      $('chat').disabled = $('return-view').disabled = true;
      $('store-guide').textContent = text('storeGuide');
    }

    function clearStorageResult() {
      clearStorageSnapshot();
      storeResult = null;
      picture('store-image', '');
      info('store-message', '');
    }

    function clearStorageSnapshot() {
      if (!snapshotTimer) return;
      clearTimeout(snapshotTimer);
      snapshotTimer = 0;
      window.reBotSim?.previewWristObservation?.(null);
    }

    function showStorageSnapshot(data) {
      clearStorageSnapshot();
      if (document.hidden || (!data.targets.length && !data.depth) || (pane.hidden && tools.hidden) || panel.hidden) return;
      const layer = document.getElementById('toggle-mujoco-scene');
      if (layer?.checked) layer.click();
      window.reBotSim?.previewWristStorage?.(data, calibration.storage.slots);
      snapshotTimer = setTimeout(clearStorageSnapshot, 44000);
    }

    function describePart(part) {
      const dimensions = part.shape === 'cylinder' ? 'Ø' + part.width_mm :
        [part.length_mm, part.width_mm].join(' × ');
      return text(part.color) + ' · ' + dimensions + ' × ' + part.height_mm + ' mm';
    }

    function describeScene(scene) {
      if (!scene.targets.length) return text('none');
      if (!scene.jobs.length) return scene.completed
        ? (english() ? 'Stored and verified ' + scene.completed + ' part(s).' :
          '已收纳并复核 ' + scene.completed + ' 件物块。') : text('already');
      const count = scene.jobs.length;
      const lines = [english() ? count + ' to store · ' + scene.placed + ' in place' :
        '待收纳 ' + count + ' 件 · 已在位 ' + scene.placed + ' 件'];
      for (const job of scene.jobs) {
        const target = scene.targets[job.target];
        lines.push(text(target.color) + ' #' + target.number + '  →  S' + (job.slot+1) +
          '   ·   XY ' + [target.x, target.y].map(millimetres).join(' / ') + ' mm');
      }
      return lines.join('\n');
    }

    function renderStorage(waiting, ready) {
      const layout = calibration.storage;
      const slots = layout?.slots || [];
      const editable = ready && !waiting && !!layout;
      const hasView = Boolean(layout?.xyz);
      const unavailable = !editable || !hasView || !slots.length;
      $('store-badge').textContent = text(!ready ? 'empty' : storing ? 'busy' : !hasView ? 'teachPending' : 'ready');
      if (hasView && !storing) $('store-badge').textContent = slots.length + (english() ? ' slots' : ' 个收纳位');
      $('store-badge').classList.toggle('online', hasView && !!slots.length);
      $('view-pose').hidden = !hasView;
      $('view-pose').textContent = hasView ? text('view') + ' XYZ  ' + layout.xyz.map(millimetres).join(' / ') + ' mm' : '';
      $('record-view').textContent = text(hasView ? 'replaceView' : 'recordView');
      $('record-view').disabled = !editable;
      $('edit-block').disabled = busy;
      $('add-slot').disabled = !editable || !hasView || slots.length >= layout.limit;
      try {
        $('slot-source').textContent = describePart(args('storage_slot'));
      } catch {
        $('slot-source').textContent = text($('color').value) + (english() ? ' · Set dimensions' : ' · 请填写实测尺寸');
      }
      $('store-preview').disabled = $('store-arm').disabled = unavailable;
      $('chat').disabled = $('return-view').disabled = unavailable || !armed();
      $('chat').hidden = $('return-view').hidden = storing;
      $('store-stop').hidden = !storing || (!returning && chatStopVisible);
      $('store-stop').disabled = !executing;
      $('store-guide').textContent = text(armed() ? 'armed' : 'storeGuide');
      $('store-result').hidden = !storeResult;
      $('store-result').textContent = storeResult ? describeScene(storeResult) : '';
      if (ready && !layout) info('store-message', 'service', 'warn');
      if (layout?.invalid) info('store-message', 'layout_invalid', 'warn');
      if (displayedLayout !== layout || displayedLanguage !== english()) {
        displayedLayout = layout;
        displayedLanguage = english();
        $('slots').replaceChildren(...slots.map((slot, i) => {
          const li = document.createElement('li');
          li.className = 'he-row';
          const label = document.createElement('span');
          const name = 'S' + (i+1) + ' · ' + describePart(slot);
          label.textContent = name + '\nXY  ' + [slot.x, slot.y].map(millimetres).join(' / ') + ' mm';
          const button = document.createElement('button');
          button.type = 'button';
          const setLabel = key => {
            button.textContent = text(key);
            button.setAttribute('aria-label', text(key) + ' ' + name);
          };
          setLabel('removeSlot');
          let confirming = false;
          button.addEventListener('click', () => {
            if (confirming) return editStorage('remove', i);
            confirming = true;
            setLabel('removeConfirm');
          });
          button.addEventListener('blur', () => { confirming = false; setLabel('removeSlot'); });
          li.append(label, button);
          return li;
        }));
      }
      for (const button of $('slots').querySelectorAll('button')) button.disabled = !editable;
    }

    function setupProblem(needSlots = true) {
      if (!client.connected || !topic) return 'offline';
      if (depthError) return depthError;
      if (busy) return 'busy';
      if (calibration.samples_invalid) return 'samples_invalid';
      if (!calibration.saved || calibration.count || calibration.draft) return 'unverified';
      const layout = calibration.storage;
      if (!layout?.revision) return 'service';
      if (needSlots && layout.invalid) return 'layout_invalid';
      if (needSlots && !layout.xyz) return 'no_observation';
      if (needSlots && !layout.slots.length) return 'no_slot';
      return '';
    }

    async function storageStatus() {
      if (!loaded && !busy) await run('status');
      const problem = setupProblem();
      if (problem) return { ok: false, error: text(problem) };
      const count = calibration.storage.slots.length;
      const status = english() ? count + ' taught slots.' : '已记录观察位和 ' + count + ' 个收纳位。';
      return { ok: true, text: status + '\n' + text(!canMove() ? 'locked' : armed() ? 'armed' : 'disarmed') };
    }

    async function scanTable() {
      if (!rgbd) return editStorage('preview');
      if (!loaded && !busy && !depthError) await run('status');
      const problem = nominal() && loaded && calibration.nominal && !busy ? '' : setupProblem(false);
      if (problem) return { ok: false, error: text(problem) };
      const result = await run('depth_scene', true);
      if (!result?.depth) return { ok: false, error: text(result?.error || 'stopped') };
      const { targets, depth } = result;
      const lines = [english() ? '3D scan · ' + targets.length + ' part(s) in view' :
        '三维扫描 · 视野内识别到 ' + targets.length + ' 件物块'];
      if (nominal()) lines.unshift('URDF · ' + (depth.preview_only ? text('previewOnly') : text('urdfTip')));
      for (const item of targets) {
        lines.push('#' + item.number + ' ' + describePart(item) + '\nXYZ  ' +
          [item.x, item.y, item.z].map(millimetres).join(' / ') + ' mm');
      }
      if (depth.issues.length) lines.push(text(depth.issues[0]));
      return { ok: true, text: lines.join('\n') };
    }

    async function editStorage(op, index = 0) {
      if (!loaded && !busy) await run('status');
      const preview = op === 'preview';
      const problem = setupProblem(preview);
      if (problem) return { ok: false, error: text(problem) };
      const token = generation;
      if (!preview) disarm();
      invalidate();
      clearStorageResult();
      busy = true;
      info('store-message', 'busy');
      render();
      try {
        const { data, image } = await call('storage_' + op, {
          revision: calibration.storage.revision, target_index: index
        });
        if (generation !== token) throw new Error('stopped');
        if (preview) {
          if (document.hidden) throw new Error('stopped');
          storeResult = data;
          picture('store-image', image);
          showStorageSnapshot(data);
          info('store-message', data.jobs.length ? 'previewOK' : '', 'ok');
          return { ok: true, text: describeScene(data) };
        }
        calibration.storage = data.storage;
        info('store-message', { observe: 'viewSaved', slot: 'slotSaved', remove: 'slotRemoved' }[op], 'ok');
      } catch (e) {
        if (token === generation) {
          disarm();
          info('store-message', e.message, 'warn');
        }
        return { ok: false, error: text(e.message) };
      } finally {
        if (token === generation) { busy = false; render(); }
      }
    }

    async function executeStorage(progress, viewOnly = false) {
      const problem = setupProblem() || (!armed() ? 'disarmed' : !canMove() ? 'locked' : '');
      disarm();
      if (problem) {
        render();
        return { ok: false, error: text(problem) };
      }
      invalidate();
      clearStorageResult();
      const token = generation;
      const layout = calibration.storage;
      let revision = layout.revision, completed = 0;
      const valid = () => token === generation && executing && storing && !!topic &&
        calibration.storage === layout && client.namespace === 'rebot_arm_rs';
      busy = storing = executing = true;
      returning = viewOnly;
      render();
      const update = (key, item) => {
        const prefix = item ? item.number + '/' + item.total + ' · ' + text(item.color) + ' → S' + item.slot + ' · ' : '';
        info('store-message', key);
        progress(prefix + text(key));
      };
      async function request(op) {
        if (!valid()) throw new Error('stopped');
        if (op === 'recheck') clearStorageSnapshot();
        const start = performance.now();
        const { data, image } = await call('storage_' + op, { revision });
        if (!valid()) throw new Error('stopped');
        if (['confirm', 'recheck', 'release'].includes(op) && performance.now()-start > 1000) throw new Error('expired');
        revision = data.revision;
        if (op === 'scan' || op === 'verify' || op === 'preview') {
          storeResult = data;
          completed = data.completed || 0;
          picture('store-image', image);
          if (data.depth && op !== 'preview') showStorageSnapshot(data);
          render();
        }
        return data;
      }
      try {
        const result = await store(layout.slots, valid, update, text, request, viewOnly);
        if (!valid()) throw new Error('stopped');
        if (viewOnly) showStorageSnapshot(result);
        info('store-message', viewOnly && result.jobs.length ? 'previewOK' : '', 'ok');
        return { ok: true, text: describeScene(result) };
      } catch (e) {
        const key = valid() && Object.hasOwn(words, e.message) ? e.message : 'stopped';
        if (token === generation) {
          clearStorageSnapshot();
          info('store-message', key, 'warn');
        }
        const prefix = english() ? completed + ' verified. ' : '已复核 ' + completed + ' 件。';
        return { ok: false, error: prefix + text(key) };
      } finally {
        if (token === generation) {
          busy = storing = executing = returning = false;
          render();
        }
      }
    }

    $('record-view').addEventListener('click', () => editStorage('observe'));
    $('add-slot').addEventListener('click', () => editStorage('slot'));
    $('edit-block').addEventListener('click', () => $('color').focus());
    $('store-preview').addEventListener('click', () => editStorage('preview'));
    $('return-view').addEventListener('click', () => executeStorage(() => {}, true));
    $('store-stop').addEventListener('click', () => cancel());
    // Keep Stop in the persistent status bar if the chat header scrolls
    // away or the operator switches to another panel during a run.
    if (window.IntersectionObserver) {
      new IntersectionObserver(entries => {
        chatStopVisible = entries.at(-1).intersectionRatio >= .95;
        $('store-stop').hidden = !storing || (!returning && chatStopVisible);
      }, { threshold: .95 }).observe(document.getElementById('llm-stop'));
    }
    $('store-arm').addEventListener('change', () => {
      const checked = $('store-arm').checked;
      disarm();
      if (checked) {
        const problem = setupProblem() || (!canMove() ? 'locked' : '');
        if (problem) info('store-message', problem, 'warn');
        else {
          if (observation) invalidate();
          info('store-message', '');
          $('store-arm').checked = true;
          armedUntil = performance.now() + 120000;
          armTimer = setTimeout(() => { disarm(); render(); }, 120000);
        }
      }
      render();
    });
    $('chat').addEventListener('click', () => {
      if (!armed()) return;
      document.getElementById('tab-tools').click();
      window.llmUI?.openStorage();
    });
    disarm();

    function showTarget() {
      if (localCloud(observation?.depth)) return;
      if (document.hidden || (!selected() && !observation?.depth) || (pane.hidden && !(observation?.chat && !tools.hidden))
          || panel.hidden || executing) return;
      const scene = document.getElementById('toggle-mujoco-scene');
      if (scene?.checked) scene.click();
      const block = observation.depth ? selected() : args('detect');
      window.reBotSim?.previewWristObservation?.(selected(), block, observation.plan, observation.depth);
    }

    function invalidate() {
      survey = null;
      $('sweep-ack').checked = false;
      if ($('local-dialog').open) $('local-dialog').close();
      localView?.update(null);
      window.reBotSim?.previewWristObservation?.(null);
      clearTimeout(expiry);
      observation = null;
      renderedDepth = null;
      $('depth-parts').replaceChildren();
      picture('depth-image', '');
      info('depth-message', '');
      $('target').replaceChildren();
      $('ack').checked = false;
      for (const id of reference) $(id).value = '';
      $('block-image').hidden = true;
      $('block-image').removeAttribute('src');
      blockMessage('');
    }

    function picture(id, encoded) {
      const el = $(id);
      el.hidden = !encoded;
      if (encoded) el.src = 'data:image/jpeg;base64,' + encoded;
      else el.removeAttribute('src');
    }

    function args(operation) {
      const cylinder = $('shape').value === 'cylinder';
      const values = { operation, session_id: session, camera_topic: topic, mount: nominal() ? 'urdf' : fixed() ? 'fixed' : 'wrist',
        square_mm: Number($('square').value),
        board_height_mm: Number($('backing').value), color: $('color').value, shape: $('shape').value,
        width_mm: Number($('width').value), length_mm: Number($(cylinder ? 'width' : 'length').value),
        height_mm: Number($('height').value), revision: observation?.revision || '',
        target_index: Number($('target').value) || 0 };
      if (!fixed() && ['sample', 'undo', 'reset', 'solve', 'verify'].includes(operation)) {
        values.revision = calibration.sample_revision || '';
      }
      if (['sample', 'solve', 'verify', 'fixed_solve', 'fixed_verify'].includes(operation) &&
          !['square', 'backing'].every(name => $(name).checkValidity())) throw new Error('badBoard');
      if (['fixed_solve', 'fixed_verify'].includes(operation)) {
        if (!['table-z', ...anchors].every(id => $(id).checkValidity() && $(id).value !== '')) {
          throw new Error('fixed_reference');
        }
        values.table_z_mm = Number($('table-z').value);
        values.reference_xy_mm = anchors.map(id => Number($(id).value));
      }
      if (nominal() && ['confirm', 'recheck'].includes(operation)) {
        if (!hasReference()) throw new Error('urdf_reference');
        values.reference_xy_mm = reference.map(id => Number($(id).value));
      }
      if (['detect', 'plan', 'confirm', 'recheck', 'storage_slot'].includes(operation) &&
          (!(values.length_mm >= values.width_mm) || !['width', 'height', ...(cylinder ? [] : ['length'])]
            .every(name => $(name).checkValidity()))) throw new Error('dimensions');
      return values;
    }

    async function call(operation, overrides) {
      const request = { ...args(operation), ...overrides };
      const quick = ['confirm', 'recheck', 'storage_confirm', 'storage_recheck', 'storage_release'].includes(operation);
      let response;
      try {
        response = await client.callService('/' + client.namespace + '/vision/wrist', 'rebotarm_msgs/srv/WristVision',
          request, { retryOnTimeout: false, timeoutMs: quick || operation === 'sweep_capture' ? 1500 : 20000 });
      } catch { throw new Error('service'); }
      if (!response.success) {
        const error = new Error(response.message === 'square' ? 'badBoard' : response.message);
        if (response.data_json) {
          try { error.diagnostics = JSON.parse(response.data_json).diagnostics; } catch {}
        }
        throw error;
      }
      return { data: JSON.parse(response.data_json), image: response.image_jpeg_base64 };
    }

    // Survey clouds can be compared in the base frame. They are never a
    // detection, a grasp revision, a calibration, or a storage observation.
    function showSweepView(depth) {
      if (depth?.frame !== 'base' || depth.mount !== 'urdf' || !depth.preview_only ||
          !Array.isArray(depth.objects) || depth.objects.length ||
          !Array.isArray(depth.issues) || depth.issues.length ||
          (!depth.merged && ![depth.tilt_deg, depth.rms_mm, depth.table_mm, depth.coverage].every(Number.isFinite))) {
        throw new Error('depth_frame');
      }
      observation = { depth, targets: [], revision: '' };
    }

    function refreshSweepLock() {
      const review = survey?.phase === 'review';
      const ready = review && !busy && !pane.hidden && !panel.hidden && !document.hidden && !!canSweep?.();
      $('sweep-ack').disabled = !ready;
      if (!ready) $('sweep-ack').checked = false;
      $('sweep-start').disabled = !ready || !$('sweep-ack').checked;
      if (review) {
        const key = ready ? 'sweepReady' : 'sweepLock';
        if ($('sweep-message').textContent !== text(key)) info('sweep-message', key, ready ? '' : 'warn');
      }
    }

    function renderSweep(waiting, ready) {
      $('sweep').hidden = !nominal();
      if (!nominal()) return;
      const support = !!calibration.sweep && !!sweep;
      const running = survey?.phase === 'running';
      const review = survey?.phase === 'review';
      const count = survey?.views.length || 0;
      $('sweep-progress').textContent = count + ' / 5';
      $('sweep-preview').hidden = running;
      $('sweep-preview').disabled = waiting || !ready || !support;
      $('sweep-review').hidden = !review;
      $('sweep-stop').hidden = !running;
      $('sweep-stop').disabled = !executing;
      $('sweep-views').hidden = busy || !count;
      if (review) {
        const peak = Math.max(...survey.route.flatMap(q => q.map((v, i) => Math.abs(v-survey.route[0][i]))));
        const angle = (peak*180/Math.PI).toFixed(1);
        $('sweep-route').textContent = english() ?
          'Camera offset from start · left/right ±25 mm (Y), front/back ±25 mm (X)\n8 legs · max joint change ' + angle + '° · ≤ 0.12 rad/s' :
          '相机相对起点 · 左右 Y ±25 mm，前后 X ±25 mm\n往返共 8 段 · 单关节最大变化 ' + angle + '° · ≤ 0.12 rad/s';
        refreshSweepLock();
      } else if (running) {
        const name = text(viewButtons[survey.index+1].dataset.he);
        $('sweep-message').textContent = name + ' · ' + text(survey.message);
        $('sweep-message').dataset.tone = '';
      } else {
        const msg = survey?.message || (loaded && !support ? 'sweepUpgrade' : '');
        info('sweep-message', msg, msg === 'sweepDone' ? 'ok' : 'warn');
        if (msg === 'sweep_obstacle' && Number.isFinite(survey?.maxHeight)) {
          $('sweep-message').textContent += (english() ? ' Highest return ' : ' 测得最高约 ') + survey.maxHeight + ' mm';
        }
      }
      viewButtons.forEach((button, i) => {
        const view = i ? survey?.views[i-1] : survey?.merged;
        button.disabled = busy || !view;
        button.setAttribute('aria-pressed', String(!!view && observation?.depth === view));
      });
    }

    function sweepError(error) {
      if (error.message === 'expired') return 'sweepExpired';
      if (error.message === 'stopped') return 'sweepStopped';
      if (error.message === 'look_down') return 'sweep_view';
      if (error.message === 'unreachable') return 'sweepUnreachable';
      if (error.message === 'frame') return 'sweepFrame';
      return Object.hasOwn(words, error.message) ? error.message : 'processing';
    }

    async function previewSweep() {
      if (busy || !nominal() || $('sweep-preview').disabled || pane.hidden || document.hidden) return;
      disarm();
      invalidate();
      clearStorageResult();
      const run = survey = { phase: 'checking', message: 'sweepWaiting', views: [] };
      const token = generation;
      busy = true;
      render();
      try {
        const { data } = await call('sweep_preview');
        if (survey !== run || token !== generation) return;
        if (pane.hidden || document.hidden || panel.hidden) throw new Error('stopped');
        if (!data.revision || !Array.isArray(data.route) || data.route.length !== 5 ||
            data.route.some(q => !Array.isArray(q) || q.length !== 6 || !q.every(Number.isFinite)) ||
            JSON.stringify(data.offsets_mm) !== '[[0,0],[0,25],[0,-25],[25,0],[-25,0]]') {
          throw new Error('sweepRoute');
        }
        showSweepView(data.depth);
        Object.assign(run, { phase: 'review', route: data.route, revision: data.revision });
        expiry = setTimeout(() => {
          if (survey !== run || run.phase !== 'review') return;
          run.phase = 'expired';
          run.message = 'sweepExpired';
          render();
        }, 45000);
      } catch (e) {
        run.phase = 'error';
        run.maxHeight = e.diagnostics?.max_height_mm;
        run.message = sweepError(e);
      } finally {
        if (token === generation) { busy = false; render(); }
      }
    }

    async function executeSweep() {
      refreshSweepLock();
      if ($('sweep-start').disabled || !nominal() || survey?.phase !== 'review') return;
      const run = survey, token = generation;
      const valid = () => survey === run && generation === token && executing && nominal() && !!topic &&
        !depthError && !document.hidden && !pane.hidden && !panel.hidden && !document.querySelector('dialog[open]');
      clearTimeout(expiry);
      run.phase = 'running';
      busy = executing = true;
      function progress(message, index) {
        run.index = index;
        run.message = message;
        renderSweep(true, false);
      }
      async function capture(index) {
        if (!valid() || index !== run.views.length) throw new Error('stopped');
        progress('sweepCapture', index);
        const before = performance.now();
        const { data } = await call('sweep_capture', { revision: run.revision, target_index: index });
        if (!valid()) throw new Error('stopped');
        if (performance.now()-before > 1200 || data.index !== index ||
            (index === 0 && JSON.stringify(data.route) !== JSON.stringify(run.route)) ||
            (index < 4 ? !data.revision || data.revision === run.revision : data.revision !== '')) {
          throw new Error('expired');
        }
        showSweepView(data.depth);
        run.revision = data.revision;
        run.views.push(data.depth);
        render();
      }
      progress('sweepSettle', 0);
      render();
      $('sweep-stop').focus({ preventScroll: true });
      $('sweep-stop').scrollIntoView({ block: 'nearest' });
      try {
        await sweep(run.route, valid, progress, text, capture);
        if (!valid() || run.views.length !== 5) throw new Error('stopped');
        run.message = 'sweepDone';
      } catch (e) {
        run.maxHeight = e.diagnostics?.max_height_mm;
        run.message = executing ? sweepError(e) : 'sweepStopped';
      } finally {
        if (token === generation) {
          busy = executing = false;
          run.phase = 'finished';
          if (survey === run && run.views.length) {
            try {
              run.merged = { frame: 'base', mount: 'urdf', preview_only: true, issues: [], objects: [],
                merged: run.views.length, cloud: window.combineTableClouds(run.views.map(view => view.cloud)) };
              showSweepView(run.merged);
            } catch { run.message = 'depth_frame'; }
          }
          render();
        }
      }
    }

    $('sweep-preview').addEventListener('click', previewSweep);
    $('sweep-ack').addEventListener('change', refreshSweepLock);
    $('sweep-start').addEventListener('click', executeSweep);
    $('sweep-stop').addEventListener('click', () => cancel());
    viewButtons.forEach((button, i) => button.addEventListener('click', () => {
      if (busy || !survey || button.disabled) return;
      showSweepView(i ? survey.views[i-1] : survey.merged);
      render();
    }));

    async function run(op, chat = false) {
      if (busy || !client.connected || !topic) return;
      if (!chat) disarm();
      clearStorageResult();
      const token = generation;
      const vision = ['detect', 'plan', 'depth_scene'].includes(op);
      const fromScene = op === 'depth_scene' || (op === 'plan' && observation?.fromScene);
      const message = fromScene ? 'depth-message' : vision ? 'message' : 'cal-message';
      if (!vision) diagnostics = null;
      busy = true;
      if (op !== 'plan') invalidate();
      else clearTimeout(expiry);
      info(message, op === 'depth_scene' ? 'depthBusy' : 'busy');
      render();
      try {
        // The device catalogue appears before the first decoded frame after
        // USB reconnect. Wait only for a user-requested, read-only scan.
        if (op === 'depth_scene' && performance.now() - lastFeedAt > 500) {
          info(message, 'depthWait');
          const deadline = performance.now() + 5000;
          while (performance.now() - lastFeedAt > 500 && performance.now() < deadline) {
            await new Promise(resolve => setTimeout(resolve, 80));
            if (token !== generation) return;
            if (document.hidden || !needsFeed()) throw new Error('stopped');
          }
          info(message, 'depthBusy');
        }
        let { data, image } = await call(fixed() && ['solve', 'verify'].includes(op) ? 'fixed_' + op : op);
        if (token !== generation) return;
        if (op === 'status' && rgbd && !nominal() && autoMount && !gravityHere && !gravityPending &&
            !data.count && !data.draft && !data.samples_invalid &&
            data.saved_mount === 'fixed' && !fixed()) {
          $('mount').value = 'fixed';
          ({ data, image } = await call('status'));
        }
        if (token !== generation) return;
        if (vision) {
          if (document.hidden) throw new Error('stopped');
          if (rgbd && (!data.depth || data.depth.mount !== $('mount').value)) throw new Error('depth_frame');
          data.fromScene = fromScene;
          data.chat = chat;
          observation = data;
          $('target').replaceChildren(...data.targets.map((item, i) => new Option('#' + item.number, String(i))));
          if (op === 'depth_scene') applyMeasurement();
          picture(rgbd ? 'depth-image' : 'block-image', image);
          showTarget();
          const issue = data.depth?.issues[0];
          if (data.depth) info('depth-message', issue || (data.plan ? 'review' : selected() ? 'sceneSelect' : 'none'),
            issue || !selected() ? 'warn' : 'ok');
          blockMessage(issue || (data.plan ? 'review' : selected() ? 'found' : 'none'),
            selected() && !issue ? 'ok' : 'warn');
          if (selected() || (data.depth && !data.depth.preview_only)) expiry = setTimeout(() => {
            invalidate();
            info(message, 'expired', 'warn');
            render();
          }, 44000);
          return data;
        } else {
          if (rgbd && !data.rgbd) throw new Error('service');
          calibration = data;
          const profile = data.draft || data.saved;
          const board = data.board || (op === 'status' && profile &&
            [profile.square_mm, profile.board_height_mm]);
          if (board) {
            $('square').value = board[0];
            $('backing').value = board[1];
          }
          if (fixed() && profile && op === 'status') {
            $('table-z').value = (profile.base_board[2][3]*1000-profile.board_height_mm).toFixed(1);
            anchors.forEach((key, i) => $(key).value = profile.metrics.reference_xy_mm?.[i] ?? '');
          }
          if (op === 'status' && !loaded && data.saved && !data.count && !data.draft && !data.samples_invalid &&
              !gravity?.state().active) {
            $('calibration').open = false;
          }
          loaded = true;
          picture('board-image', image);
          const result = { check: 'checked', sample: 'autosaved', verify: 'saved', solve: 'draft' };
          if (op === 'status' && data.count && data.sample_revision && !data.draft) result.status = 'restored';
          const problem = data.incompatible ? 'profile' : data.saved_mount && !data.saved ? 'mount' : '';
          if (!fixed() && !nominal() && !data.sample_revision && (op === 'sample' || (op === 'status' && !problem))) {
            info(message, op === 'sample' ? 'captured' : 'legacy_samples', 'warn');
          } else if (data.samples_invalid) info(message, 'samples_invalid', 'warn');
          else info(message, result[op] || problem, problem && !result[op] ? 'warn' : 'ok');
          if (op === 'verify') blockMessage('saved', 'ok');
        }
      } catch (e) {
        if (token !== generation) return;
        if (vision) invalidate();
        else {
          diagnostics = e.diagnostics || null;
          picture('board-image', '');
        }
        info(nominal() && !vision ? 'depth-message' : message, e.message, 'warn');
        return { error: e.message };
      } finally {
        if (token === generation) {
          busy = false;
          render();
          if (op === 'plan' && observation?.plan) $('review').scrollIntoView({ block: 'nearest' });
          if (op === 'detect' && observation?.depth) $('depth').scrollIntoView({ block: 'nearest' });
        }
      }
    }

    async function execute(aboveOnly) {
      if (busy || !observation?.plan || !$('ack').checked || (nominal() && !hasReference())) return;
      if (!canMove()) return blockMessage('locked', 'warn');
      const token = generation;
      const reviewed = observation.plan;
      const valid = () => token === generation && executing && !!topic;
      busy = executing = true;
      window.reBotSim?.previewWristObservation?.(null);
      clearTimeout(expiry);
      blockMessage('confirm');
      render();
      $('stop').scrollIntoView({ block: 'nearest' });
      let result;
      try {
        const started = performance.now();
        const { data } = await call('confirm');
        if (!valid() || performance.now() - started > 1000 ||
            JSON.stringify(data.plan) !== JSON.stringify(reviewed)) throw new Error('expired');
        observation.revision = data.revision;
        await move(data.plan, aboveOnly, valid, key => blockMessage(key), text, async () => {
          const start = performance.now();
          const check = await call('recheck');
          if (!valid() || performance.now() - start > 1000 ||
              JSON.stringify(check.data.plan) !== JSON.stringify(reviewed)) throw new Error('expired');
        });
        result = aboveOnly ? 'reached' : 'held';
      } catch (e) {
        result = Object.hasOwn(words, e.message) ? e.message : 'stopped';
      } finally {
        if (token === generation) {
          busy = executing = false;
          invalidate();
          blockMessage(result, ['reached', 'held'].includes(result) ? 'ok' : 'warn');
          render();
        }
      }
    }

    function cancel(notify = true) {
      disarm();
      if (!executing) return;
      executing = false;
      if (notify) stop();
      if (survey?.phase === 'running') {
        survey.message = 'sweepStopped';
        renderSweep(true, false);
        return;
      }
      info(storing ? 'store-message' : 'message', 'stopped', 'warn');
    }

    function source(next, hasDepth = false, error = '', isD435i = false, switchMount = false) {
      hasDepth = !!next && hasDepth;
      if (!hasDepth) error = '';
      isD435i = hasDepth && isD435i;
      if (topic === next && rgbd === hasDepth && depthError === error && d435i === isD435i && !switchMount) return;
      const paused = calibration.count && calibration.sample_revision && !switchMount &&
        (!next || (next === topic && error));
      cancel();
      ++generation;
      if (next !== topic || rgbd !== hasDepth || d435i !== isD435i) {
        const useUrdf = preferUrdf && isD435i && !gravity?.state().active && !gravityPending;
        autoMount = !useUrdf;
        $('mount').value = useUrdf ? 'urdf' : 'wrist';
      }
      d435i = isD435i;
      topic = next;
      rgbd = hasDepth;
      depthError = error;
      for (const id of ['table-z', ...anchors]) $(id).value = '';
      drawFeed(null);
      busy = loaded = storing = returning = false;
      // Keep just the last acknowledged count while disconnected. The next
      // status response supplies fresh measurements, never a cached plan.
      calibration = paused ? { paused: true, count: calibration.count, sample_revision: calibration.sample_revision } : {};
      diagnostics = null;
      invalidate();
      clearStorageResult();
      restoreSize();
      picture('board-image', '');
      $('calibration').open = true;
      info('cal-message', paused && !next ? 'samples_offline' :
        depthError || (!client.connected ? 'offline' : next ? '' : 'camera'), depthError ? 'warn' : '');
      render();
      syncFeed();
      if (next && !depthError && !pane.hidden) run('status');
    }

    $('mount').addEventListener('change', () => {
      autoMount = false;
      preferUrdf = false;
      source(topic, rgbd, depthError, d435i, true);
    });
    $('urdf-start').addEventListener('click', () => {
      if ($('urdf-start').disabled || !d435i || nominal()) return;
      $('mount').value = 'urdf';
      $('mount').dispatchEvent(new Event('change'));
      $('mount').focus({ preventScroll: true });
      $('depth').scrollIntoView({ block: 'nearest' });
    });
    for (const key of ['a', 'b', 'c']) {
      $('read-' + key).addEventListener('click', async () => {
        if (!fixed() || busy || !client.connected || !topic) return;
        const token = generation;
        disarm();
        invalidate();
        clearStorageResult();
        busy = true;
        info('cal-message', 'busy');
        render();
        try {
          const { data } = await call('read_tcp');
          if (token !== generation) return;
          $(key + 'x').value = millimetres(data.xyz[0]);
          $(key + 'y').value = millimetres(data.xyz[1]);
          info('cal-message', 'readOK', 'ok');
        } catch (e) {
          if (token === generation) info('cal-message', e.message, 'warn');
        } finally {
          if (token === generation) { busy = false; render(); }
        }
      });
    }
    $('scan').addEventListener('click', () => run('depth_scene'));
    $('enlarge').addEventListener('click', () => {
      if (!localCloud(observation?.depth)) return;
      $('local-dialog').append($('local-view'));
      $('local-dialog').showModal();
      $('local-cloud').focus({ preventScroll: true });
    });
    $('local-close').addEventListener('click', () => $('local-dialog').close());
    $('local-dialog').addEventListener('close', () => {
      $('local').prepend($('local-view'));
      if (!$('local').hidden) $('enlarge').focus({ preventScroll: true });
    });
    for (const key of ['angle', 'top', 'side']) {
      $(key).addEventListener('click', () => localView?.preset(key));
    }
    $('depth-style').addEventListener('change', () => window.reBotSim?.setDepthPoints?.($('depth-style').value === 'points'));
    $('depth-plan').addEventListener('click', () => run('plan'));
    $('clear').addEventListener('click', () => {
      disarm();
      invalidate();
      clearStorageResult();
      render();
    });
    for (const op of ['check', 'sample', 'undo', 'reset', 'solve', 'verify', 'status', 'detect', 'plan']) {
      $(op).addEventListener('click', () => run(op));
    }
    for (const id of params) {
      $(id).addEventListener('input', () => {
        disarm();
        clearStorageResult();
        invalidate();
        if (id === 'color') restoreSize();
        else {
          const sizes = Object.fromEntries(params.slice(1).map(k => [k, $(k).value]));
          try { localStorage.setItem(storageKey(), JSON.stringify(sizes)); } catch {}
        }
        render();
      });
    }
    $('target').addEventListener('change', () => { showTarget(); render(); });
    $('ack').addEventListener('change', render);
    for (const id of reference) $(id).addEventListener('input', () => {
      $('ack').checked = false;
      render();
    });
    $('above').addEventListener('click', () => execute(true));
    $('pick').addEventListener('click', () => execute(false));
    $('stop').addEventListener('click', cancel);
    $('export').addEventListener('click', () => {
      if (!calibration.saved) return;
      const blob = new Blob([JSON.stringify({ topic, ...calibration.saved }, null, 2)], { type: 'application/json' });
      const link = document.createElement('a');
      link.href = URL.createObjectURL(blob);
      link.download = 'rs-wrist-calibration.json';
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    });
    const translate = () => {
      for (const el of labels) el.textContent = text(el.dataset.he);
      $('local-cloud').setAttribute('aria-label', text('points') + ' · D435i');
      for (const id of ['view-live', 'chat-live']) $(id).setAttribute('aria-label', text('live'));
      for (const id of ['message', 'cal-message', 'store-message', 'depth-message']) {
        if ($(id).dataset.message) $(id).textContent = text($(id).dataset.message);
      }
      render();
    };
    new MutationObserver(() => {
      if (!pane.hidden && topic && !loaded && !depthError) run('status');
      if (pane.hidden) {
        if (executing && !storing) cancel();
        if (survey?.phase === 'review') refreshSweepLock();
        window.reBotSim?.previewWristObservation?.(null);
      } else showTarget();
    }).observe(pane, { attributes: true, attributeFilter: ['hidden'] });
    const feedObserver = new MutationObserver(() => {
      if (panel.hidden || (pane.hidden && tools.hidden)) {
        if (survey && executing) cancel();
        clearStorageSnapshot();
        if (observation?.depth) window.reBotSim?.previewWristObservation?.(null);
      } else if (observation?.depth) showTarget();
      syncFeed();
    });
    for (const el of [panel, pane, tools]) {
      feedObserver.observe(el, { attributes: true, attributeFilter: ['hidden'] });
    }
    document.addEventListener('visibilitychange', () => {
      if (!document.hidden) return;
      cancel();
      if (rgbd && !executing) {
        invalidate();
        clearStorageResult();
        render();
      }
    });
    window.addEventListener('pagehide', cancel);
    client.addEventListener('status', e => {
      if (e.detail.state === 'closed') {
        if (gravityHere || gravityPending || gravity?.state().active) gravityNotice = 'gravityLost';
        gravityHere = false;
        source('');
      }
      if (e.detail.state === 'open') {
        gravityNotice = '';
        info('cal-message', 'camera');
      }
      refreshGravity();
    });
    window.rebotI18n?.onLangChange(translate);
    restoreSize();
    info('cal-message', 'offline');
    translate();
    return { source, cancel, active: () => executing || !!gravityPending || gravityHere,
      refreshGravity, needsFeed, drawFeed, storage: {
      preview: () => editStorage('preview'), scan: scanTable, status: storageStatus, execute: executeStorage,
      stop: () => cancel(), disarm
    } };
  };
})();
