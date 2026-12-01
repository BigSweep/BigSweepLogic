"""Compile the Arduino-independent lease policy and test timeout/clock rollover."""
from pathlib import Path
import subprocess


def test_relay_lease_expires_without_automatic_reenable(tmp_path):
    header = Path(__file__).parents[1] / 'arduino/relay_controller'
    source = tmp_path/'test.cpp'
    source.write_text(r'''
#include "relay_watchdog.h"
#include <cassert>
int main() {
  RelayWatchdog watchdog;
  assert(!watchdog.healthy(0));
  watchdog.reset(100);
  assert(watchdog.healthy(600));
  assert(!watchdog.healthy(601));
  // The sketch must turn outputs off on expiry; a new heartbeat is permission
  // only and does not issue an ON command.
  bool relay_on = true;
  if (!watchdog.healthy(601)) relay_on = false;
  watchdog.expire(601);
  watchdog.heartbeat(700);
  assert(!watchdog.healthy(701) && !relay_on);
  watchdog.reset(702);
  assert(watchdog.healthy(702) && !relay_on);
  watchdog.reset(UINT32_MAX - 100);
  assert(watchdog.healthy(100));
  assert(!watchdog.healthy(501));
}
''')
    executable = tmp_path/'relay_watchdog_test'
    subprocess.run(['c++', '-std=c++14', '-Wall', '-Werror', '-I', str(header),
                    str(source), '-o', str(executable)], check=True, capture_output=True)
    subprocess.run([str(executable)], check=True, capture_output=True)
