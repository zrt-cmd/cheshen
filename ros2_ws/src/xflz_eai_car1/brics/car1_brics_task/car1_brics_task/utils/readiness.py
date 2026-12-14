"""启动就绪自检：启动早期一次性探活各依赖服务，输出诊断 + 排查建议。

经验：感知节点在构造函数里同步预加载模型，失败直接崩（throw/raise），
启动进程本身不感知失败，导致任务状态机在缺失服务上无限 RETRY 死磕，
从日志看不出是哪个模块没起来。本模块把"探活 + 明确结论 + 排查建议"
集中起来，供启动自检日志与 handle_init 门禁复用。
"""
# 各依赖模块：探活方式（service / topic / llm）
# kind: 'service' = ROS2 服务是否在 graph 中
#       'topic'   = ROS2 话题是否在 graph 中（无服务、只有话题的模块，如相机）
#       'llm'     = HTTP GET <url>/v1/models
CHECKS = [
    {
        'name': 'NAV', 'kind': 'service',
        # Nav2 /navigate_to_pose 是 action server，graph 里注册的是其 5 个底层 service，
        # 其中 send_goal 是核心；/navigate_to_pose 本身不作为 service 名出现。
        # 探 send_goal 才能正确反映 Nav2 是否激活。
        'service': '/navigate_to_pose/_action/send_goal',
        'help': '检查雷达 /scan 是否输出、map 是否加载；看 car1_navigation 日志有无崩溃',
    },
    {
        'name': 'ARM', 'kind': 'service',
        'service': '/arm_controller/go_home',
        'help': '检查 arm_controller 是否因串口/舵机失败退出；看串口 /dev/car1_stm32',
    },
    {
        'name': 'CAMERA', 'kind': 'topic',
        'topic': '/ascamera_hp60c/camera_publisher/rgb0/camera_info',
        'help': 'HP60C 相机无服务、只有话题；检查 USB 枚举、depth_camera.launch 日志',
    },
    {
        'name': 'OCR', 'kind': 'service',
        'service': '/ocr_node/ocr',
        'help': '检查 ocr_node 是否崩（det/rec rknn 模型路径）；'
                'models/ 下 ppocrv4_det_i8.rknn、ppocrv4_rec_fp16.rknn',
    },
    {
        'name': 'CUBE', 'kind': 'service',
        'service': '/cube_detector/detect',
        'help': '检查 cube_detector 是否崩（item_detect.rknn 加载/init_runtime）；'
                '是否缺 ros2_venv 的 PYTHONPATH',
    },
    {
        'name': 'KWS', 'kind': 'topic',
        # 唤醒词引擎（wake_word_node 内部 KWS）。该话题出现即 wake_word_node 已
        # 同步初始化完 KWS+ASR+LLM（__init__ 阻塞到 LLM 就绪才注册话题）。
        'topic': '/interaction/wake_word/detected',
        'help': '唤醒词引擎；检查 wake_word_node 是否崩（zipformer_kws 模型路径、麦克风）',
    },
    {
        'name': 'ASR', 'kind': 'topic',
        # 语音识别（wake_word_node 内部 ASR）。话题由 wake_word_node 发布。
        'topic': '/interaction/asr/text',
        'help': 'ASR 语音识别；检查 wake_word_node 是否崩（zipformer_onnx 模型路径）',
    },
    {
        'name': 'TTS', 'kind': 'topic',
        # tts_node 用话题 /interaction/tts/speak 接收播报文本（订阅），不是 service；
        # is_speaking 是它发布的状态话题。探 topic 才正确反映 tts_node 就绪。
        'topic': '/interaction/tts/is_speaking',
        'help': '检查 tts_node 是否崩（Matcha-TTS onnx 模型路径）',
    },
    {
        'name': 'LLM', 'kind': 'llm',
        'url': 'http://127.0.0.1:8080',  # wake_word_node 内嵌 flask_server(Qwen) 端口
        'help': '语音意图分类 LLM（wake_word_node 内嵌 Qwen 0.8B）；检查 8080 端口'
                '服务、Qwen rkllm 模型路径',
    },
]

# handle_init 门禁强制的"启动成功"模块：未就绪即判启动失败转 FAILED。
# 语音链路（KWS/ASR/LLM/TTS）是正式启动的必要条件（任务靠语音触发 + 播报），
# 故纳入门禁。加载慢（TTS/LLM 数秒）由 _startup_check_thread 的长窗口 +
# 持续重查兜底，不会"先失败后成功"。
# （VLM 未在本工程 launch 启动、任务代码零调用，属死依赖，不探活）
CORE_GATE = ['NAV', 'ARM', 'CAMERA', 'OCR', 'CUBE', 'KWS', 'ASR', 'TTS', 'LLM']


def _llm_ready(url: str, timeout: float = 3.0) -> bool:
    """HTTP 探活 LLM 服务 /v1/models。url 形如 http://127.0.0.1:8080。"""
    try:
        import requests
        r = requests.get(f'{url.rstrip("/")}/v1/models', timeout=timeout)
        return r.status_code == 200
    except Exception:
        return False


def check_everything(node, llm_url='') -> dict:
    """一次性探活全部模块，返回 {模块名: (就绪bool, 建议str)}。

    service/topic 类：直接查 node.get_service_names_and_types() /
      node.get_topic_names_and_types() 是否含目标名。该调用在 spin 后就绪、
      非阻塞、类型无关，避免建 client 带 srv 类型的负担。
    llm ：HTTP /v1/models。
    """
    try:
        graph_svc = {n for n, _t in node.get_service_names_and_types()}
    except Exception:
        graph_svc = set()
    try:
        graph_top = {n for n, _t in node.get_topic_names_and_types()}
    except Exception:
        graph_top = set()

    results = {}
    for c in CHECKS:
        name = c['name']
        if c['kind'] == 'service':
            ready = (c['service'] in graph_svc)
        elif c['kind'] == 'topic':
            ready = (c['topic'] in graph_top)
        elif c['kind'] == 'llm':
            ready = _llm_ready(c.get('url') or llm_url)
        else:
            ready = False
        results[name] = (ready, c['help'])
    return results


def print_startup_report(node, results: dict) -> str:
    """把自检结果打印成诊断日志，返回一行"总结"（是否全部成功 + 失败模块名）。

    输出独立光标行（node.get_logger().info 每次一行），便于在日志末尾看到。
    """
    summary = []
    soft_missing = []
    node.get_logger().info('========== [STARTUP] 模块就绪自检 ==========')
    for name, (ready, help_) in results.items():
        if ready:
            node.get_logger().info(f'  [STARTUP] {name:6s} ✔  就绪')
        elif name in CORE_GATE:
            summary.append(name)
            node.get_logger().warn(f'  [STARTUP] {name:6s} ✘  未就绪. 排查建议: {help_}')
        else:
            soft_missing.append(name)
            node.get_logger().warn(f'  [STARTUP] {name:6s} ✘  (软依赖)未就绪，不阻塞任务. 排查建议: {help_}')
    node.get_logger().info('========== [STARTUP] 自检结束 ==========')
    if not summary:
        # 核心模块全部就绪。软依赖(TTS等)未就绪只提示，不判启动失败。
        if soft_missing:
            node.get_logger().warn(
                f'[STARTUP] 核心模块全部就绪，软依赖未就绪（不阻塞）: {", ".join(soft_missing)}')
        node.get_logger().info('[STARTUP] ✔✔ 核心模块就绪，可正常执行任务')
        return 'OK'
    node.get_logger().error(
        f'[STARTUP] ✘ 启动失败，以下核心模块未就绪: {", ".join(summary)}。'
        f'请按上面每条 ✘ 的“排查建议”逐项检查。')
    return f'FAILED: {", ".join(summary)}'
