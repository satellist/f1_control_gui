"""管理背景子程序（ros2 launch / ros2 run / python 腳本），取代開很多個終端。"""
import os
import signal
import subprocess
import threading

from PyQt5.QtCore import QObject, pyqtSignal


class ProcessManager(QObject):
    # key, 一行輸出
    output = pyqtSignal(str, str)
    # key, 是否執行中
    state_changed = pyqtSignal(str, bool)
    # key, return code
    finished = pyqtSignal(str, int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._procs = {}
        self._titles = {}
        self._lock = threading.Lock()

    # ------------------------------------------------------------------
    def is_running(self, key):
        with self._lock:
            p = self._procs.get(key)
        return p is not None and p.poll() is None

    def running_keys(self):
        with self._lock:
            items = list(self._procs.items())
        return [k for k, p in items if p.poll() is None]

    def pid(self, key):
        with self._lock:
            p = self._procs.get(key)
        return p.pid if p is not None and p.poll() is None else None

    def title(self, key):
        return self._titles.get(key, key)

    # ------------------------------------------------------------------
    def start(self, key, title, cmd, cwd=None, env_extra=None):
        """啟動一個子程序；已在執行則不重複啟動。回傳是否成功。"""
        if self.is_running(key):
            self.output.emit(key, f'[{title}] 已經在執行中')
            return False

        env = os.environ.copy()
        env['PYTHONUNBUFFERED'] = '1'          # python 節點即時輸出
        env['RCUTILS_COLORIZED_OUTPUT'] = '0'  # 不要 ANSI 顏色碼
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        if env_extra:
            env.update(env_extra)

        self._titles[key] = title
        self.output.emit(key, f'$ {" ".join(cmd)}')
        try:
            p = subprocess.Popen(
                cmd,
                cwd=cwd,
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                text=True,
                encoding='utf-8',
                errors='replace',
                bufsize=1,
                start_new_session=True,  # 自己一個 process group，停止時整組一起收
            )
        except Exception as e:  # noqa: BLE001
            self.output.emit(key, f'[{title}] 啟動失敗: {e}')
            return False

        with self._lock:
            self._procs[key] = p
        self.state_changed.emit(key, True)
        threading.Thread(target=self._reader, args=(key, p), daemon=True).start()
        return True

    def _reader(self, key, p):
        try:
            for line in p.stdout:
                self.output.emit(key, line.rstrip('\n'))
        except Exception:  # noqa: BLE001
            pass
        rc = p.wait()
        self.output.emit(key, f'[{self.title(key)}] 已結束 (return code {rc})')
        self.state_changed.emit(key, False)
        self.finished.emit(key, rc)

    # ------------------------------------------------------------------
    def stop(self, key, sigint_timeout=6.0, sigterm_timeout=3.0):
        """先送 SIGINT（等同 Ctrl+C，節點會送停車指令），逾時再 SIGTERM / SIGKILL。"""
        with self._lock:
            p = self._procs.get(key)
        if p is None or p.poll() is not None:
            return
        self.output.emit(key, f'[{self.title(key)}] 停止中 (Ctrl+C)…')

        def _escalate():
            for sig, timeout in ((signal.SIGINT, sigint_timeout),
                                 (signal.SIGTERM, sigterm_timeout),
                                 (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    return
                try:
                    p.wait(timeout=timeout)
                    return
                except subprocess.TimeoutExpired:
                    self.output.emit(key, f'[{self.title(key)}] 沒有回應，改送 {sig.name}')

        threading.Thread(target=_escalate, daemon=True).start()

    def stop_all(self):
        for key in self.running_keys():
            self.stop(key)

    def wait_all(self, timeout):
        """阻塞等待所有子程序結束（關閉視窗時使用）。"""
        import time
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.running_keys():
                return True
            time.sleep(0.1)
        # 最後手段
        with self._lock:
            procs = list(self._procs.values())
        for p in procs:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        return False
