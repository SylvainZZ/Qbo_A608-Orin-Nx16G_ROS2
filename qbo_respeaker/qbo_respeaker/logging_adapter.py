"""Fixed-severity call sites for rclpy's Humble logger."""


def log_ros_message(logger, level, message):
    # RcutilsLogger caches severity per caller (function, file, line, bytecode
    # position). A single getattr(logger, level)(message) call site cannot
    # alternate INFO and WARN: Humble raises ValueError on the first change.
    if level == 'info':
        logger.info(message)
    elif level == 'warning':
        logger.warning(message)
    else:
        raise ValueError(f'Unsupported ReSpeaker log level: {level}')
