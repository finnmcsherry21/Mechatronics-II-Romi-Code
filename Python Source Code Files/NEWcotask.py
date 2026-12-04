
import micropython
import utime
import gc

class RunningStatistics:

    def __init__(self):
        self.reset()

    def reset(self):
        self.count = 0
        self.mean = 0.0
        self.sum_squared_difference = 0.0
        self.maximum = 0.0

    def update(self, value):
        value = float(value)
        self.count += 1
        difference = value - self.mean
        self.mean += difference / self.count
        self.sum_squared_difference += difference * (value - self.mean)

        if self.count == 1 or value > self.maximum:
            self.maximum = value

    @property
    def std(self):
        if self.count < 2:
            return 0.0
        return (self.sum_squared_difference / self.count) ** 0.5

_PROF_HEADER = ('┌───────────┬───┬───────┬──────┬───────────────────────┬───────────────────────┐\n'
                '│           │   │       │      │     DURATION (ms)     │     LATENCY (ms)      │\n'
                '│ TASK NAME │PRI│PERIOD │ RUNS ├───────┬───────┬───────┼───────┬───────┬───────┤\n'
                '│           │   │ (ms)  │      │  AVG  │  MAX  │ STDEV │  AVG  │  MAX  │ STDEV │\n'
                '├───────────┼───┼───────┼──────┼───────┼───────┼───────┼───────┼───────┼───────┤\n')
_PROF_FOOTER = ('└───────────┴───┴───────┴──────┴───────┴───────┴───────┴───────┴───────┴───────┘\n')
_PROF_ROW_PERIODIC = ('│{:<11.11s}'    # Name
                      '│{:3d}'         # Priority
                      '│{:7.1f}'       # Period
                      '│{:6d}'         # Runs
                      '│{:7.3f}'       # Avg Duration
                      '│{:7.3f}'       # Max Latency
                      '│{:7.3f}'       # St.Dev Duration
                      '│{:7.3f}'       # Avg Latency
                      '│{:7.3f}'       # Max Latency
                      '│{:7.3f}│\n')   # St.Dev Latency
_PROF_ROW_APERIODIC = ('│{:<11.11s}'   # Name
                       '│{:3d}'        # Priority
                       '│   -   '      # (No period)
                       '│{:6d}'        # Runs
                       '│{:7.3f}'      # Avg Duration
                       '│{:7.3f}'      # Max Latency
                       '│{:7.3f}'      # St.Dev Duration
                       '│{:7.3f}'      # Avg Latency
                       '│{:7.3f}'      # Max Latency
                       '│{:7.3f}│\n')  # St.Dev Latency



class Task:


    def __init__(self, run_fun, name="NoName", priority=0, period=None,
                 profile=False):

        # The generator function that implements the task.
        self._run_gen = run_fun

        # The name of the task, hopefully a short and descriptive string.
        self.name = name

        # The task's priority, an integer with higher numbers meaning higher
        # priority.
        self.priority = int(priority)

        # The period, in microseconds, between runs of the task's generator. If
        # the period is None, the task is triggered through go() instead of a
        # time base.
        if period is not None:
            self.period = int(period * 1000)
            self._next_run = utime.ticks_add(utime.ticks_us(), self.period)
        else:
            self.period = period
            self._next_run = None

        # Parameters used by the profiler to track task performance
        self._runtime_stats = RunningStatistics()
        self._latency_stats = RunningStatistics()

        # Flag which enables profiling of execution time and basic statistics.
        self._prof = profile
        self.reset_profile()

        self.go_flag = False

        self._trigger_time = None


    def schedule(self) -> bool:
        if self.ready(): # Check if the task is ready to run

            self.go_flag = False

            if self._prof:
                stime = utime.ticks_us()

                if self.period is None and self._trigger_time is not None:
                    late = utime.ticks_diff(stime, self._trigger_time)
                    self._latency_stats.update(late)

            next(self._run_gen)

            if self._prof:
                etime = utime.ticks_us()
                self._runs += 1
                runt = utime.ticks_diff(etime, stime)
                if self.period is None or self._runs > 2:
                    self._runtime_stats.update(runt)

            return True

        else:
            return False


    @micropython.native
    def ready(self) -> bool:

        if self.period is not None:
            current_time = utime.ticks_us()
            late = utime.ticks_diff(current_time, self._next_run)
            if late >= 0:
                self.go_flag = True
                self._next_run = utime.ticks_add(current_time, self.period)

                if self._prof:
                    self._latency_stats.update(late)

        return self.go_flag


    def set_period(self, new_period):
        if new_period is None:
            self.period = None
            self._next_run = None
        else:
            self.period = int(new_period * 1000)
            self._next_run = utime.ticks_add(utime.ticks_us(), self.period)


    def reset_profile(self):
        self._runs = 0
        self._runtime_stats.reset()
        self._latency_stats.reset()


    def go(self):
        if self._prof and self.period is None and not self.go_flag:
            self._trigger_time = utime.ticks_us()
        self.go_flag = True

    def profile(self):
        if self.period is not None:
            return (self.name,
                    self.priority,
                    self.period/1000,
                    self._runs,
                    self._runtime_stats.mean/1000,
                    self._runtime_stats.maximum/1000,
                    self._runtime_stats.std/1000,
                    self._latency_stats.mean/1000,
                    self._latency_stats.maximum/1000,
                    self._latency_stats.std/1000)
        else:
            return (self.name,
                    self.priority,
                    self._runs,
                    self._runtime_stats.mean/1000,
                    self._runtime_stats.maximum/1000,
                    self._runtime_stats.std/1000,
                    self._latency_stats.mean/1000,
                    self._latency_stats.maximum/1000,
                    self._latency_stats.std/1000)


    def __repr__(self):
        rst = "Task("
        rst += f"name={self.name!r}, "
        rst += f"priority={self.priority!r}, "
        if self.period is not None:
            rst += f"period={self.period/1000.0:.1f}, "
        else:
            rst += "period=None, "
        rst += f"profile={self._prof!r}"
        rst += ")"
        return rst


class TaskList:

    def __init__(self):


        self.pri_list = []

    def append(self, task):
        new_pri = task.priority
        for pri in self.pri_list:
            if pri[0] == new_pri:
                pri.append(task)
                break


        else:
            self.pri_list.append([new_pri, 2, task])

        self.pri_list.sort(key=lambda pri: pri[0], reverse=True)


    @micropython.native
    def rr_sched(self):
        for pri in self.pri_list:
            for task in pri[2:]:
                task.schedule()


    @micropython.native
    def pri_sched(self):
        for pri in self.pri_list:

            tries = 2
            length = len(pri)
            while tries < length:
                ran = pri[pri[1]].schedule()
                tries += 1
                pri[1] += 1
                if pri[1] >= length:
                    pri[1] = 2
                if ran:
                    return

    def profile(self):
        gc.collect()
        ret_str = _PROF_HEADER
        for pri in self.pri_list:
            for task in pri[2:]:
                if task.period is not None:
                    ret_str += _PROF_ROW_PERIODIC.format(*task.profile())
                else:
                    ret_str += _PROF_ROW_APERIODIC.format(*task.profile())
        ret_str += _PROF_FOOTER

        return ret_str


task_list = TaskList()
