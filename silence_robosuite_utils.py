from contextlib import contextmanager
import os
import sys


@contextmanager
def suppress_all_output():
    """
    To avoid annoying logs from robosuite controller like during reset():
        [robosuite WARNING] The config has defined for the controller "left", but the robot does not have this component. Skipping, but make sure this is intended.Removing the controller config for left from self.part_controller_config. (robot.py:151)
    To silence annoying Redirects system-level stdout (FD 1) and stderr (FD 2) to os.devnull.
    This silences C-libraries, MuJoCo, and Python Logging.
    """
    # Open the null device (platform agnostic)
    with open(os.devnull, 'w') as fnull:
        # Save the original file descriptors
        try:
            # Get the file descriptors for stdout and stderr
            stdout_fd = sys.stdout.fileno()
            stderr_fd = sys.stderr.fileno()

            # Duplicate the original FDs so we can restore them later
            saved_stdout_fd = os.dup(stdout_fd)
            saved_stderr_fd = os.dup(stderr_fd)

            try:
                # Redirect stdout and stderr to the null device
                os.dup2(fnull.fileno(), stdout_fd)
                os.dup2(fnull.fileno(), stderr_fd)
                yield
            finally:
                # Restore the original file descriptors
                os.dup2(saved_stdout_fd, stdout_fd)
                os.dup2(saved_stderr_fd, stderr_fd)

                # Close the duplicates
                os.close(saved_stdout_fd)
                os.close(saved_stderr_fd)
        except Exception:
            # Fallback for environments where access to FDs is restricted
            # (e.g., some IDE consoles or Jupyter Notebooks)
            yield
