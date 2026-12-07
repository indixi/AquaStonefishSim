"""Linux ownership checks for roslaunch nodes, which use separate sessions."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid


OWNER_ENV = 'MULTI_COOPERATE_RUNTIME_OWNER'


class ProcessTable:
    def __init__(self, root='/proc', kill=os.kill):
        self.root = Path(root)
        self.kill = kill
        self.known = {}
        if not self.root.is_dir():
            raise OSError('restart supervision requires Linux /proc')

    def _identity(self, pid):
        try:
            fields = (self.root / str(pid) / 'stat').read_text(errors='replace').rpartition(') ')[2].split()
            if len(fields) < 20:
                raise OSError('cannot read process identity for PID %s' % pid)
            # Fields start at state (#3); starttime is field #22.
            if fields[0] in ('Z', 'X'):
                return None
            return pid, fields[19]
        except (FileNotFoundError, ProcessLookupError):
            return None

    def _belongs(self, pid, token):
        try:
            environment = (self.root / str(pid) / 'environ').read_bytes().split(b'\0')
            return (OWNER_ENV + '=' + token).encode() in environment
        except (FileNotFoundError, ProcessLookupError):
            return False

    def members(self, token):
        result = set()
        # Previously seen children remain owned even if their environment later
        # becomes unreadable. Identity changes distinguish reused PIDs.
        for member in self.known.get(token, set()):
            if self._identity(member[0]) == member:
                result.add(member)
        for path in self.root.iterdir():
            if not path.name.isdigit():
                continue
            pid = int(path.name)
            try:
                member = self._identity(pid)
                if member and self._belongs(pid, token):
                    result.add(member)
            except PermissionError:
                # Other users' processes are not readable and are not ours.
                continue
        self.known[token] = result
        return result

    def signal(self, member, token, number):
        # Recheck both starttime and ownership immediately before signaling.
        # Never use a process name, global pkill, or a stale PID alone.
        if self._identity(member[0]) != member or not self._belongs(member[0], token):
            return
        try:
            self.kill(member[0], number)
        except ProcessLookupError:
            pass


class OwnedLaunch:
    """Popen-like poll returns only when launcher AND owned descendants exit.

    Graceful shutdown escalates at 5/8 seconds so normal cleanup fits inside
    the outer roslaunch's default 15-second SIGINT grace period. If a process
    still lives after SIGKILL, poll keeps returning None: no new run may start.
    """
    def __init__(self, command, popen=subprocess.Popen, table=None, clock=time.monotonic):
        self.table = table if table is not None else ProcessTable()
        self.clock = clock
        self.token = uuid.uuid4().hex
        self.stop_started = None
        self.sent = {}
        environment = os.environ.copy()
        environment[OWNER_ENV] = self.token
        self.process = popen(command, stdin=subprocess.DEVNULL, start_new_session=True, env=environment)

    def stop(self):
        if self.stop_started is None:
            self.stop_started = self.clock()
        self._advance_cleanup()

    def _advance_cleanup(self):
        elapsed = self.clock() - self.stop_started
        number = signal.SIGKILL if elapsed >= 8.0 else signal.SIGTERM if elapsed >= 5.0 else signal.SIGINT
        members = self.table.members(self.token)
        for member in members:
            if self.sent.get(member) != number:
                self.table.signal(member, self.token, number)
                self.sent[member] = number
        return members

    def poll(self):
        code = self.process.poll()
        if code is not None and self.stop_started is None:
            self.stop()  # A crashed launcher must not abandon its robot nodes.
        if self.stop_started is not None:
            members = self._advance_cleanup()
            if members:
                return None
        return code
