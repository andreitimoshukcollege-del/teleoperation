"""Tests of recon-run.sh's failure paths around the robot (review round 3): femtod_job.py (the full scan's records
confirmed and never left on the robot), the run-folder prune, the joint observer's coverage of the still, the still's
name from its accepted line, the warm server's socket check without fuser, and the bounded waits. The shell pieces are
cut out of the scripts by name and run with bash, so the tests check the scripts' own text. Standard library only.

    cd robot/recon && python3 -m unittest discover -s tests -p 'test_robot_link*.py'
"""

import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
RECON = os.path.dirname(HERE)
sys.path.insert(0, RECON)

import femtod_job as fj  # noqa: E402

RUN_SH = os.path.join(RECON, "recon-run.sh")
WARM_SH = os.path.join(RECON, "recon-warm.sh")


def script_text(path):
    with open(path) as f:
        return f.read()


def shell_fn(name, path=RUN_SH):
    """A function's definition as the script has it, the last one when it is defined twice (as bash calls it): from
    `name() {` to the first `}` alone at the same indent, or the one line when its braces close on it."""
    lines = script_text(path).splitlines()
    found = None
    for i, ln in enumerate(lines):
        if not re.match(r"^\s*%s\(\) \{" % re.escape(name), ln):
            continue
        if ln.count("{") == ln.count("}"):
            found = ln.strip() + "\n"
            continue
        indent = ln[:len(ln) - len(ln.lstrip())]
        out = [ln]
        for ln2 in lines[i + 1:]:
            out.append(ln2)
            if re.match(r"^%s\}\s*$" % re.escape(indent), ln2):
                break
        else:
            raise AssertionError("no end to function %s in %s" % (name, path))
        found = "\n".join(out) + "\n"
    if found is None:
        raise AssertionError("no function %s in %s" % (name, path))
    return found


def shell_var(name, path=RUN_SH):
    """A single-quoted multi-line variable's value as the script assigns it (NAME='...')."""
    m = re.search(r"^%s=(?:\$[A-Z_]+)?'(.*?)'\n" % re.escape(name), script_text(path), re.S | re.M)
    assert m, "no %s='...' in %s" % (name, path)
    return m.group(1)


def bash(script, env=None, timeout=30, cwd=None):
    e = dict(os.environ)
    e.update(env or {})
    return subprocess.run(["bash", "-c", script], capture_output=True, text=True, env=e, timeout=timeout, cwd=cwd)


# ---- femtod_job.py, against a fake femtoctl ----

# The fake femtoctl answers status and stop from a state file (FAKE_STATE, JSON: job, last_job, recordings_dir, down,
# hang); stop ends the running record: its done line names its folder, which becomes last_job. Each call is logged.
FAKE_FEMTOCTL = textwrap.dedent('''
    import json, os, sys, time
    a = [x for x in sys.argv[1:]]
    if "--run-dir" in a:
        i = a.index("--run-dir"); del a[i:i + 2]
    path = os.environ["FAKE_STATE"]
    st = json.load(open(path))
    with open(path + ".log", "a") as f:
        f.write(a[0] + "\\n")
    if st.get("hang"):
        time.sleep(60)
    if st.get("down"):
        sys.stderr.write("femtoctl: no answer\\n"); sys.exit(2)
    if a[0] == "status":
        print(json.dumps({"ok": True, "event": "status", "config": {"recordings_dir": st["recordings_dir"]},
                          "job": st.get("job"), "last_job": st.get("last_job")}))
    elif a[0] == "stop":
        j = st.get("job")
        if not j or j.get("kind") != "record":
            print(json.dumps({"ok": False, "error": "bad_request"})); sys.exit(1)
        d = st.get("job_dir")
        st["job"] = None
        st["last_job"] = {"kind": "record", "label": j["label"], "ok": True, "dir": d, "finished_s_ago": 0.1}
        json.dump(st, open(path, "w"))
        print(json.dumps({"ok": True, "event": "done", "job": "record", "dir": d, "stopped": True}))
''')

NAME = "20261218T101500Z-scan-sweep"


class FemtodJob(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="fdjob-")
        self.rec = os.path.join(self.tmp, "recordings")
        os.makedirs(self.rec)
        self.ctl = os.path.join(self.tmp, "femtoctl.py")
        with open(self.ctl, "w") as f:
            f.write(FAKE_FEMTOCTL)
        self.state = os.path.join(self.tmp, "state.json")
        self.folder = os.path.join(self.rec, NAME)
        os.makedirs(os.path.join(self.folder, "left"))
        open(os.path.join(self.folder, "left", "0.png"), "w").close()
        self.set_state()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def set_state(self, **kw):
        st = {"recordings_dir": self.rec, "job": None, "last_job": None, "job_dir": self.folder}
        st.update(kw)
        with open(self.state, "w") as f:
            json.dump(st, f)

    def calls(self):
        try:
            with open(self.state + ".log") as f:
                return f.read().split()
        except OSError:
            return []

    def run_job(self, *args):
        p = subprocess.run([sys.executable, os.path.join(RECON, "femtod_job.py"), *args, "--femtoctl", self.ctl],
                           capture_output=True, text=True, env=dict(os.environ, FAKE_STATE=self.state), timeout=60)
        return p.returncode, p.stdout + p.stderr

    def test_accepted_sees_this_runs_record(self):
        self.set_state(job={"kind": "record", "label": "scan-sweep", "elapsed_s": 1.2, "frames_written": 3})
        rc, out = self.run_job("accepted", "scan-sweep", "--within-s", "20", "--timeout-s", "2")
        self.assertEqual(rc, 0, out)
        self.assertIn("accepted record=scan-sweep", out)

    def test_accepted_does_not_take_an_older_job_of_the_same_label_for_this_runs(self):
        self.set_state(job={"kind": "record", "label": "scan-sweep", "elapsed_s": 500.0, "frames_written": 3})
        rc, out = self.run_job("accepted", "scan-sweep", "--within-s", "20", "--timeout-s", "1")
        self.assertEqual(rc, 1, out)
        self.assertIn("not accepted", out)

    def test_accepted_takes_a_record_that_already_finished(self):
        self.set_state(last_job={"kind": "record", "label": "scan-still", "ok": True, "dir": "/x", "finished_s_ago": 0.5})
        rc, out = self.run_job("accepted", "scan-still", "--within-s", "20", "--timeout-s", "1")
        self.assertEqual(rc, 0, out)

    def test_accepted_without_femtod_is_exit_2(self):
        self.set_state(down=True)
        rc, out = self.run_job("accepted", "scan-sweep", "--timeout-s", "1")
        self.assertEqual(rc, 2, out)

    def test_discard_stops_this_runs_running_record_then_deletes_its_folder(self):
        self.set_state(job={"kind": "record", "label": "scan-sweep", "elapsed_s": 30.0, "frames_written": 99})
        rc, out = self.run_job("discard", "scan-sweep", "--within-s", "60")
        self.assertEqual(rc, 0, out)
        self.assertIn("stop", self.calls())
        self.assertFalse(os.path.exists(self.folder), out)
        self.assertIn("deleted dir=", out)

    def test_discard_never_stops_another_runs_job(self):
        self.set_state(job={"kind": "record", "label": "scan-sweep", "elapsed_s": 900.0, "frames_written": 99})
        rc, out = self.run_job("discard", "scan-sweep", "--within-s", "60")
        self.assertEqual(rc, 0, out)  # nothing of this run's to delete
        self.assertNotIn("stop", self.calls())
        self.assertTrue(os.path.isdir(self.folder))
        self.assertIn("none", out)

    def test_discard_deletes_a_finished_record_named_by_its_done_line(self):
        rc, out = self.run_job("discard", "scan-sweep", "--dir", self.folder)
        self.assertEqual(rc, 0, out)
        self.assertFalse(os.path.exists(self.folder))
        rc, out = self.run_job("discard", "scan-sweep", "--dir", self.folder)
        self.assertEqual(rc, 0, out)
        self.assertIn("gone", out)

    def test_discard_finds_the_folder_in_last_job_when_the_pc_has_no_done_line(self):
        self.set_state(last_job={"kind": "record", "label": "scan-sweep", "ok": False, "dir": self.folder,
                                 "finished_s_ago": 3.0})
        rc, out = self.run_job("discard", "scan-sweep", "--within-s", "60")
        self.assertEqual(rc, 0, out)
        self.assertFalse(os.path.exists(self.folder))

    def test_discard_refuses_when_femtod_does_not_answer(self):
        self.set_state(down=True)
        rc, out = self.run_job("discard", "scan-sweep", "--dir", self.folder)
        self.assertEqual(rc, 1, out)
        self.assertTrue(os.path.isdir(self.folder))

    def test_discard_is_bounded_when_femtoctl_hangs(self):
        self.set_state(hang=True)
        old = fj.CALL_TIMEOUT_S
        fj.CALL_TIMEOUT_S = 1.0
        try:
            t0 = time.monotonic()
            os.environ["FAKE_STATE"] = self.state
            try:
                rc = fj.main(["discard", "scan-sweep", "--dir", self.folder, "--femtoctl", self.ctl])
            finally:
                del os.environ["FAKE_STATE"]
            self.assertEqual(rc, 1)
            self.assertLess(time.monotonic() - t0, 10)
        finally:
            fj.CALL_TIMEOUT_S = old
        self.assertTrue(os.path.isdir(self.folder))

    def test_the_guard(self):
        roots = ["/dev/shm", self.rec]
        ok = fj.deletable(self.folder, roots, "scan-sweep")
        self.assertEqual(ok, os.path.realpath(self.folder))
        for bad in ("", "relative/" + NAME, self.rec + "/../recordings/" + NAME, self.rec + "/scan-sweep",
                    self.rec + "/20261218T101500Z-scan-still", self.tmp + "/" + NAME, self.rec, self.rec + "/"):
            self.assertIsNone(fj.deletable(bad, roots, "scan-sweep"), bad)
        # a link inside a root that points outside it
        outside = os.path.join(self.tmp, "elsewhere", NAME)
        os.makedirs(outside)
        link_parent = os.path.join(self.rec, "sub")
        os.makedirs(link_parent)
        os.symlink(outside, os.path.join(link_parent, NAME))
        self.assertIsNone(fj.deletable(os.path.join(link_parent, NAME), roots, "scan-sweep"))

    def test_the_guard_agrees_with_rescan_stills(self):
        import rescan_still as rs
        roots = ["/dev/shm", self.rec]
        for p in (self.folder, self.rec + "/../recordings/" + NAME, "rel/" + NAME, self.rec + "/x"):
            self.assertEqual(fj.deletable(p, roots, "scan-sweep"), rs.deletable(p, roots), p)

    def test_the_folder_is_kept_while_femtod_still_writes_it(self):
        # stop did not end it (a stuck femtod): the folder stays
        st = {"recordings_dir": self.rec, "job": {"kind": "record", "label": "scan-sweep", "elapsed_s": 5.0},
              "last_job": None, "job_dir": self.folder}
        with open(self.state, "w") as f:
            json.dump(st, f)
        stuck = FAKE_FEMTOCTL.replace('st["job"] = None', 'pass')
        with open(self.ctl, "w") as f:
            f.write(stuck)
        rc, out = self.run_job("discard", "scan-sweep", "--within-s", "60", "--dir", self.folder)
        self.assertEqual(rc, 1, out)
        self.assertIn("kept", out)
        self.assertTrue(os.path.isdir(self.folder))


# ---- recon-run.sh's shell pieces ----

class Prune(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="prune dir ")  # a space: the old `ls | xargs` split it
        self.runs = os.path.join(self.tmp, "runs")
        os.makedirs(self.runs)
        self.names = []
        for i in range(5):
            n = "2026121%dT100000Z-%s" % (i, "rescan" if i % 2 else "scan")
            os.makedirs(os.path.join(self.runs, n))
            t = 1_700_000_000 + i * 100
            os.utime(os.path.join(self.runs, n), (t, t))
            self.names.append(n)
        os.makedirs(os.path.join(self.runs, "warm"))  # not a run: never pruned
        self.cur = self.names[2]  # the current run is not the newest by mtime here

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def prune(self, keep, kinds="[a-z]+"):
        p = bash(shell_var("PRUNE_SH"), env={"D": self.runs, "KEEP": keep, "CUR": self.cur, "KINDS": kinds})
        self.assertEqual(p.returncode, 0, p.stderr)
        return sorted(os.listdir(self.runs))

    def test_keep_n_keeps_the_newest_n_counting_the_current_run(self):
        left = self.prune("3")
        self.assertEqual(left, sorted([self.cur, self.names[4], self.names[3], "warm"]))

    def test_keep_0_keeps_the_current_run(self):
        left = self.prune("0")
        self.assertEqual(left, sorted([self.cur, "warm"]))

    def test_keep_empty_or_not_a_number_prunes_nothing(self):
        self.assertEqual(len(self.prune("")), 6)
        self.assertEqual(len(self.prune("-1")), 6)
        self.assertEqual(len(self.prune("all")), 6)

    def test_the_gpu_machines_kinds_only(self):
        os.makedirs(os.path.join(self.runs, "20261201T100000Z-deliver"))
        left = self.prune("1", kinds="(scan|rescan)")
        self.assertEqual(left, sorted([self.cur, "warm", "20261201T100000Z-deliver"]))

    def test_the_script_prunes_through_it_on_both_machines(self):
        s = script_text(RUN_SH)
        self.assertNotIn("xargs -r rm -rf --\n", s.replace(shell_var("PRUNE_SH"), ""))
        self.assertIn('bash -c "$PRUNE_SH"', shell_var("PREP_SH"))
        self.assertRegex(s, r'D=\$SESSION/runs KEEP=\$\{RECON_KEEP_RUNS:-20\} CUR=\$\(basename "\$LRUN"\)')


STUBS = '''
now_cs() { NOW=${FAKE_NOW:-1000}; }
cs_s() { printf '%d.%02d' $(( $1 / 100 )) $(( $1 % 100 )); }
mark() { :; }; st() { :; }; remote() { :; }
rl() { echo "rl $*" >> "$LRUN/rl.log"; [ "$1" = robothost ] && echo false; return 0; }
just() { echo "just $*" >> "$LRUN/rl.log"; return 1; }
T0C=0
'''


class ObserverCoverage(unittest.TestCase):
    def setUp(self):
        self.lrun = tempfile.mkdtemp(prefix="lrun-")
        self.still = os.path.join(self.lrun, "still")
        os.makedirs(self.still)
        with open(os.path.join(self.lrun, "joints-observed.txt"), "w") as f:
            f.write("joint observer: 150 frames\n motor sensed last min max\n"
                    "     1      yes   0.1000    0.1000    0.1010\n     2      yes   1.0000    1.0000    1.0000\n"
                    "     3      yes  -1.0000   -1.0000   -1.0000\n     4      yes   0.5000    0.5000    0.5000\n")

    def tearDown(self):
        shutil.rmtree(self.lrun, ignore_errors=True)

    def finish(self, o_end, t_end):
        if o_end is not None:
            with open(os.path.join(self.lrun, "observe.end"), "w") as f:
                f.write("%s\n" % o_end)
        p = bash(STUBS + shell_fn("observe_finish") + 'OBS_PID=""; observe_finish "$STILL" %s; echo "rc=$?"' % t_end,
                 env={"LRUN": self.lrun, "STILL": self.still})
        return int(p.stdout.strip().splitlines()[-1][3:]), p.stdout + p.stderr

    def test_an_observer_that_outlasted_the_still_passes(self):
        rc, out = self.finish(2500, 2400)
        self.assertEqual(rc, 0, out)
        self.assertTrue(os.path.isfile(os.path.join(self.still, "joints.txt")))

    def test_an_observer_that_ended_before_the_still_is_refused(self):
        rc, out = self.finish(2300, 2400)
        self.assertEqual(rc, 4, out)
        self.assertIn("ended 1.00 s before the still did", out)
        self.assertFalse(os.path.exists(os.path.join(self.still, "joints.txt")))

    def test_an_unknown_end_is_refused(self):
        rc, out = self.finish(None, 2400)
        self.assertEqual(rc, 4, out)

    def test_without_a_still_end_there_is_no_check(self):  # femto-record's path
        rc, out = self.finish(None, "")
        self.assertEqual(rc, 0, out)

    def test_the_observer_runs_past_the_still(self):
        s = script_text(RUN_SH)
        self.assertIn('observe_start "$(( ${STILL_S%.*} + OBS_MARGIN_S ))"', s)
        self.assertIn('observe_finish "$STILL" "$T_STILL_END"', s)
        self.assertIn('observe_finish "$STILL" "$t_still_end"', s)
        self.assertNotRegex(s, r"observe_start \"\$\(\( \$\{STILL_S%\.\*\} \+ 1 \)\)\"")


class StillEvents(unittest.TestCase):
    def test_the_accepted_line_names_the_still_for_the_partial_cleanup(self):
        lrun = tempfile.mkdtemp(prefix="lrun-")
        try:
            lines = ("rescan-still: requested frames=70\n"
                     "rescan-still: accepted wait_s=13.8 frames=70 pre_frames=0 still=20261218T101500Z-rescan-still\n")
            p = subprocess.run(["bash", "-c", STUBS + shell_fn("still_events") + 'still_events text'], input=lines,
                               capture_output=True, text=True, env=dict(os.environ, LRUN=lrun), timeout=20)
            self.assertEqual(p.returncode, 0, p.stderr)
            with open(os.path.join(lrun, "still.accepted")) as f:
                self.assertEqual(f.read().strip(), "20261218T101500Z-rescan-still")
        finally:
            shutil.rmtree(lrun, ignore_errors=True)

    def test_partial_copies_go_on_any_failure_but_a_whole_stills(self):
        fn = shell_fn("femtod_still")
        self.assertIn("case $rc in 0|2|3|4|5) name=\"\" ;;", fn)
        self.assertIn('still.accepted', fn)
        self.assertIn('robot_py_t "$tmo" rescan_still.py', fn)


class Bounded(unittest.TestCase):
    def test_wait_for_gives_up(self):
        p = bash(shell_fn("wait_for") + 'sleep 30 & p=$!; t=$SECONDS; wait_for $p 1; echo "rc=$? took=$(( SECONDS - t ))"; kill $p')
        rc, took = re.search(r"rc=(\d+) took=(\d+)", p.stdout).groups()
        self.assertEqual(rc, "1")
        self.assertLessEqual(int(took), 3)

    def test_kill_tree_ends_grandchildren(self):
        p = bash(shell_fn("kill_tree") + shell_fn("wait_for") +
                 '( sleep 300 & echo $! > "$T/gc"; wait ) & p=$!; sleep 0.3; kill_tree $p; wait_for $p 3; '
                 'kill -0 $(cat "$T/gc") 2>/dev/null && echo alive || echo gone',
                 env={"T": tempfile.mkdtemp(prefix="kt-")})
        self.assertIn("gone", p.stdout)

    def test_every_femtoctl_call_on_the_robot_is_bounded(self):
        s = script_text(RUN_SH)
        # femtoctl reaches the robot through these, and nowhere else
        for m in re.finditer(r".*femtoctl_cmd\).*", s):
            line = m.group(0)
            if line.lstrip().startswith(("femtoctl_cmd()", "#")):
                continue
            self.assertRegex(line, r"robot_ssh_t ", line)
        self.assertIn("timeout --foreground -k $TMO_KILL_S 20 python3", shell_fn("femtod_up"))
        self.assertNotRegex(s, r"\brobot_py rescan_still\.py")
        self.assertIn("robot_py_t", shell_fn("femtod_job"))

    def test_cleanup_releases_the_lock_and_ends_the_background_jobs(self):
        fn = shell_fn("cleanup")
        for want in ("femtod_cleanup", 'kill_tree "$FPID"', 'kill "$FTAIL"', 'kill_tree "$OBS_PID"', "flock -u 9", "warm_stop"):
            self.assertIn(want, fn)
        self.assertIn('wait_for "$WARM_PID" 15', shell_fn("warm_stop"))
        self.assertLess(fn.index("femtod_cleanup"), fn.index("-O exit"))  # the robot's ssh master is still up

    def test_the_lock_is_free_although_a_background_job_holds_its_descriptor(self):
        tmp = tempfile.mkdtemp(prefix="lock-")
        lock = os.path.join(tmp, ".run.lock")
        script = ('exec 9>>"$L"; flock -n 9 || exit 75; sleep 30 & bg=$!; flock -u 9; '
                  'flock -n "$L" true && echo free || echo held; kill $bg')
        p = bash(script, env={"L": lock})
        self.assertIn("free", p.stdout, p.stderr)

    def test_the_warm_servers_load_wait_is_bounded(self):
        self.assertIn("[ $w -lt 1200 ]", script_text(RUN_SH))


class WarmSocketCheck(unittest.TestCase):
    """recon-warm.sh: a missing fuser must not let it delete a running server's code."""

    def in_use(self, path, with_fuser, with_python=True):
        fn = re.search(r"^in_use\(\) \{.*?return 0; \}\n", script_text(WARM_SH), re.S | re.M)
        self.assertIsNotNone(fn)
        bindir = tempfile.mkdtemp(prefix="bin-")
        if with_python:
            os.symlink(sys.executable, os.path.join(bindir, "python3"))
        if with_fuser and shutil.which("fuser"):
            os.symlink(shutil.which("fuser"), os.path.join(bindir, "fuser"))
        p = subprocess.run(["/bin/bash", "-c", fn.group(0) + 'in_use "$1"; echo "rc=$?"', "x", path],
                           capture_output=True, text=True, env={"PATH": bindir}, timeout=20)
        shutil.rmtree(bindir, ignore_errors=True)
        return p.stdout.strip().splitlines()[-1]

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="wsock-")
        self.sock = os.path.join(self.tmp, "warm.sock")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_without_fuser_a_listening_server_is_in_use(self):
        s = socket.socket(socket.AF_UNIX)
        s.bind(self.sock)
        s.listen(1)
        try:
            self.assertEqual(self.in_use(self.sock, with_fuser=False), "rc=0")
        finally:
            s.close()

    def test_without_fuser_a_stale_socket_is_free(self):
        s = socket.socket(socket.AF_UNIX)
        s.bind(self.sock)
        s.close()  # the file stays, nobody listens
        self.assertEqual(self.in_use(self.sock, with_fuser=False), "rc=1")

    def test_without_fuser_or_python_it_counts_as_in_use(self):
        s = socket.socket(socket.AF_UNIX)
        s.bind(self.sock)
        s.close()
        self.assertEqual(self.in_use(self.sock, with_fuser=False, with_python=False), "rc=0")


class DrillFindings(unittest.TestCase):
    """The headless drill's two findings (round 3, addition C): Ctrl+C killed tee, so cleanup's first line ended the run
    by SIGPIPE before the robot's record was stopped; and a record femtod refused (busy) was taken for this run's."""

    def test_ctrl_c_reaches_cleanup_and_its_lines_reach_the_log(self):
        s = script_text(RUN_SH)
        exec_line = re.search(r"^exec > >\(.*\btee .*$", s, re.M)
        self.assertIsNotNone(exec_line, "the run's output goes through a tee")
        self.assertIn("trap '' INT PIPE", shell_fn("cleanup"))
        closing = re.search(r"^ *(exec 1>&- 2>&-; .*)$", shell_fn("cleanup"), re.M)
        self.assertIsNotNone(closing, "cleanup must close its output and wait for the run's tee")
        tmp = tempfile.mkdtemp(prefix="sigint-")
        try:
            # A tee that writes every line 0.3 s late, as on a busy disk: the run may not end before its last lines are
            # in the log. (After a Ctrl+C bash's `wait` calls the tee "not a child of this shell" and returns at once.)
            os.mkdir(os.path.join(tmp, "bin"))
            with open(os.path.join(tmp, "bin", "tee"), "w") as f:
                f.write('#!/bin/bash\nwhile IFS= read -r l; do sleep 0.3; echo "$l" >> "$2"; done\n')
            os.chmod(os.path.join(tmp, "bin", "tee"), 0o755)
            script = ('LRUN=$T; ' + exec_line.group(0) + '\nTEE_PID=$!\n' + shell_fn("wait_for") + '\n'
                      'cleanup() { trap "" INT PIPE; kill -0 "$TEE_PID" 2>/dev/null && echo alive > "$T/tee"; '
                      'kill -0 "$TEE_PID" 2>/dev/null || exec >> "$LRUN/run.log" 2>&1; '
                      'for i in 1 2 3; do echo "cleanup line $i"; done; echo cleanup-done > "$T/done"\n'
                      + closing.group(1) + '\n}\n'
                      # short sleeps: one long one, started just after the signal, would not see it
                      'trap cleanup EXIT\necho started; while :; do sleep 0.2; done\n')
            # A shell started with SIGINT ignored (a suite run as a background job) can't take it back, so its children
            # never see the Ctrl+C this test sends: start it as a terminal does, with SIGINT at its default.
            path = os.path.join(tmp, "bin") + os.pathsep + os.environ["PATH"]
            p = subprocess.Popen(["setsid", "bash", "-c", script], env=dict(os.environ, T=tmp, PATH=path),
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
            for _ in range(100):
                if os.path.exists(os.path.join(tmp, "run.log")) and "started" in open(os.path.join(tmp, "run.log")).read():
                    break
                time.sleep(0.05)
            os.killpg(p.pid, 2)  # Ctrl+C: the whole process group
            p.wait(timeout=20)
            self.assertTrue(os.path.exists(os.path.join(tmp, "tee")), "Ctrl+C killed the run's tee")
            self.assertTrue(os.path.exists(os.path.join(tmp, "done")), "cleanup did not finish")
            with open(os.path.join(tmp, "run.log")) as f:
                self.assertIn("cleanup line 3", f.read())
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def refused(self, last_line, running=False):
        tmp = tempfile.mkdtemp(prefix="refused-")
        try:
            out = os.path.join(tmp, "rec.json")
            with open(out, "w") as f:
                f.write(last_line + "\n")
            pre = "sleep 5 & REC_PID=$!; " if running else 'REC_PID=""; '
            p = bash(shell_fn("rec_refused") + pre + 'REC_OUT=$O; rec_refused; echo "rc=$?"', env={"O": out})
            return p.stdout.strip().splitlines()[-1]
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_a_busy_reply_is_not_this_runs_record(self):
        self.assertEqual(self.refused('{"ok": false, "error": "busy", "message": "a record job is running"}'), "rc=0")
        self.assertEqual(self.refused('{"ok": false, "error": "bad_request"}'), "rc=0")

    def test_a_failed_or_done_record_is_this_runs(self):
        self.assertEqual(self.refused('{"ok": false, "event": "failed", "error": "camera", "dir": "/x/20261218T1Z-a"}'), "rc=1")
        self.assertEqual(self.refused('{"ok": true, "event": "done", "dir": "/x/20261218T101500Z-a"}'), "rc=1")
        self.assertEqual(self.refused(''), "rc=1")  # nothing yet

    def test_a_running_femtoctl_is_not_refused(self):
        self.assertEqual(self.refused('{"ok": false, "error": "busy"}', running=True), "rc=1")

    def test_the_slack_is_small(self):
        self.assertIn("/ 100 + 2 ))", shell_fn("rec_age_s"))
        self.assertIn("rec_refused", shell_fn("femtod_cleanup"))
        self.assertIn("rec_refused", shell_fn("femtod_record_bg"))


if __name__ == "__main__":
    unittest.main()
