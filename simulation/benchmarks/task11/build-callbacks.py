"""Rebuild selected existing C++ executables with scoped timing in an isolated overlay."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys

HERE = Path(__file__).resolve().parent
CODEX = Path(os.getenv('TASK11_ASSETS', Path.home()/'Documents/Codex')).resolve()
REPO = Path(os.getenv('TASK11_REPO', HERE.parents[2])).resolve()
WORK = Path(os.getenv('TASK11_OUTPUT_ROOT', CODEX/'task11')).resolve()
OUTPUT = WORK / 'timed-overlay'
CXX_SRC = WORK / 'timed-src'
TARGETS = [
    ('preprocess', 'roi_node', REPO/'build/preprocess', ('cloudCallback',)),
    ('preprocess', 'invalid_removal_node', REPO/'build/preprocess', ('cloudCallback',)),
    ('preprocess', 'statistical_outlier_node', REPO/'build/preprocess', ('cloudCallback',)),
    ('segment', 'euclidean_cluster_node', REPO/'build/segment', ('cloudCallback',)),
    ('registration', 'icp_node', REPO/'build/task02/build/registration', ('cloudCallback',)),
    ('registration', 'background_filter_node', REPO/'build/task02/build/registration', ('cloudCallback',)),
    ('camera', 'camera_ros_node', CODEX/'task04-tensorrt/build/camera',
     ('receive_image', 'process_latest_image', 'process_frame')),
    ('fusion', 'fusion_node', CODEX/'task08/build-jazzy/fusion', ('associate',)),
]
HELPER = r"""
#include <cstdlib>
#include <cstdio>
#include <ctime>
#include <unistd.h>

namespace {
long long task11_clock(clockid_t id) {
  timespec t{};
  clock_gettime(id, &t);
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
struct Task11Interval {
  const char *name;
  long long wall = task11_clock(CLOCK_MONOTONIC);
  long long cpu = task11_clock(CLOCK_THREAD_CPUTIME_ID);
  ~Task11Interval() {
    const long long elapsed = task11_clock(CLOCK_MONOTONIC) - wall;
    const long long active = task11_clock(CLOCK_THREAD_CPUTIME_ID) - cpu;
    static FILE *out = [] {
      const auto *directory = std::getenv("TASK11_CALLBACK_OUTPUT");
      if (!directory) return static_cast<FILE *>(nullptr);
      char path[4096];
      std::snprintf(path, sizeof(path), "%s/BINARY-%d-callbacks.csv", directory, int(getpid()));
      auto *file = std::fopen(path, "w");
      if (file) std::fputs("callback,wall_ns,elapsed_ns,thread_cpu_ns\n", file);
      return file;
    }();
    if (out) {
      std::fprintf(out, "%s,%lld,%lld,%lld\n", name, wall, elapsed, active);
      std::fflush(out);
    }
  }
};
}
"""


def timed_code(package, name, methods):
    path = REPO/'src'/package/'src'/f'{name}.cpp'
    code = path.read_text()
    for method in methods:
        pattern = r'(\bvoid\s+' + method + r'\([^{}]*?\)\s*\{)'
        code, count = re.subn(pattern, r'\1' + f'\n    Task11Interval task11_timer{{"{method}"}};',
                              code)
        if count != 1:
            raise ValueError(f'{path}: {method} matches {count}')
    if name == 'camera_ros_node':
        old_qos = 'image_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),'
        new_qos = ('image_topic_, std::getenv("TASK11_RELIABLE_CAMERA") '
                   '? rclcpp::QoS(rclcpp::KeepLast(1)).reliable() '
                   ': rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),')
        if code.count(old_qos) != 1:
            raise ValueError('camera image input QoS did not match existing source')
        code = code.replace(old_qos, new_qos)
        for call in ('car_det_->Predict(frame)', 'armor_det_->Predict(pack.first[ci])'):
            label = call.split('_det_')[0] + '_Predict'
            code = code.replace(call, f'[&]() {{ Task11Interval timing{{"{label}"}}; return {call}; }}()')
    return HELPER.replace('BINARY', name)+'\n'+code


def build(target):
    package, name, base, methods = target
    original = base/'CMakeFiles'/f'{name}.dir'
    text = (original/'flags.make').read_text()
    flags = []
    for key in ('CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS'):
        flags += shlex.split(re.search(r'^'+key+r' = *(.*)$', text, re.M)[1])
    source = CXX_SRC/f'{name}.cpp'
    source.write_text(timed_code(package, name, methods))
    obj = source.with_suffix('.o')
    binary = OUTPUT/'lib'/package/name
    binary.parent.mkdir(parents=True, exist_ok=True)
    with (CXX_SRC/f'{name}.log').open('w') as log:
        subprocess.run(['/usr/bin/c++', *flags, '-I', str(REPO/'src'/package/'src'), '-c', str(source), '-o', str(obj)],
                       check=True, stdout=log, stderr=log, cwd=base)
        command = shlex.split((original/'link.txt').read_text())
        old_obj = next(arg for arg in command if arg.endswith(f'/{name}.cpp.o'))
        command[command.index(old_obj)] = str(obj)
        command[command.index('-o')+1] = str(binary)
        subprocess.run(command, check=True, stdout=log, stderr=log, cwd=base)
    package_index = OUTPUT/'share/ament_index/resource_index/packages'
    package_index.mkdir(parents=True, exist_ok=True)
    (package_index/package).touch()
    print(name, flush=True)


if __name__ == '__main__':
    CXX_SRC.mkdir(parents=True, exist_ok=True)
    os.nice(10)
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(build, [target for target in TARGETS
                              if not sys.argv[1:] or target[1] in sys.argv[1:]]))
