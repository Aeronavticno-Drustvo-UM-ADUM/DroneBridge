"""Fault-inject real production serial reads without ESP32 hardware or drivers."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


def production_read_function():
    """Extract the production wrapper so tests execute its actual error handling."""
    source = (Path(__file__).resolve().parents[1] / "main/db_serial.c").read_text()
    start = source.index("int db_read_serial(")
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


class SerialReadContract(unittest.TestCase):
    """Check both driver selections against errors, empty input and valid reads."""

    def test_driver_faults(self):
        """A negative or invalid driver count must never reach unsigned consumers."""
        compiler = shutil.which(os.environ.get("CC", "cc"))
        if compiler is None:
            self.skipTest("A host C compiler is required")
        prefix = r'''
#include <assert.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>
typedef unsigned int uint;
#define UART_NUM 1
#define TAG "TEST"
static unsigned logs, calls, diag_errors, diag_rx;
static int driver_result;
#define ESP_LOGW(...) ((void)++logs)
#define pdTRUE 1
typedef enum { UART_DATA, UART_FIFO_OVF, UART_BUFFER_FULL, UART_FRAME_ERR, UART_PARITY_ERR } uart_event_type_t;
typedef struct { uart_event_type_t type; size_t size; } uart_event_t;
typedef enum { DB_DIAG_SERIAL_RX, DB_DIAG_SERIAL_ERROR } db_diag_stage_t;
static void *s_uart_events;
/* Count diagnostics so the test can check that errors and data are both recorded. */
static void db_diag_record(db_diag_stage_t stage, uint32_t bytes) {
    (void)bytes;
    if (stage == DB_DIAG_SERIAL_ERROR) diag_errors++;
    else diag_rx++;
}
/* No UART event queue exists on the host; never reports an event. */
static int xQueueReceive(void *queue, void *item, int timeout) {
    (void)queue; (void)item; (void)timeout;
    return 0;
}
/* Return injected status without writing outside the supplied buffer. */
static int fake_read(void *buffer, size_t length) {
    assert(buffer != NULL && length > 0);
    calls++;
    return driver_result;
}
/* Emulate the UART driver's signed byte-count/error return contract. */
static int uart_read_bytes(int number, void *buffer, uint length, int timeout) {
    assert(number == UART_NUM && timeout == 0);
    return fake_read(buffer, length);
}
/* Emulate USB/JTAG with the same injected driver statuses. */
static int usb_serial_jtag_read_bytes(void *buffer, size_t length, int timeout) {
    assert(timeout == 0);
    return fake_read(buffer, length);
}
'''
        suffix = r'''
/* Check the production wrapper's contract before unsigned consumers use it. */
int main(void) {
    uint8_t buffer[64] = {0};
    const int errors[] = {-1, -7, INT_MIN, 65, INT_MAX};
    for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
        driver_result = errors[i];
        const int result = db_read_serial(buffer, sizeof(buffer));
        assert(result == 0);
        assert((uint16_t)result == 0 && (unsigned int)result == 0);
    }
    for (int i = 0; i <= (int)sizeof(buffer); i++) {
        driver_result = i;
        assert(db_read_serial(buffer, sizeof(buffer)) == i);
    }
    unsigned before = calls;
    assert(db_read_serial(NULL, sizeof(buffer)) == 0);
    assert(db_read_serial(buffer, 0) == 0);
    assert(calls == before);
    driver_result = -1;
    for (unsigned i = 0; i < 1000; i++) {
        assert(db_read_serial(buffer, sizeof(buffer)) == 0);
    }
    assert(logs > 0 && logs < 100);
    assert(diag_errors == 1005 && diag_rx == sizeof(buffer));
    (void)s_uart_events;
    return 0;
}
'''
        with tempfile.TemporaryDirectory(prefix="db-serial-contract-") as directory:
            work = Path(directory)
            source = work / "serial_read.c"
            source.write_text(prefix + production_read_function() + suffix)
            env = os.environ.copy()
            sdk = Path("/Library/Developer/CommandLineTools/SDKs/MacOSX15.4.sdk")
            if sys.platform == "darwin" and sdk.exists():
                env["SDKROOT"] = str(sdk)
            env["ASAN_OPTIONS"] = "detect_leaks=0"
            for backend in ("uart", "usb_jtag"):
                with self.subTest(backend=backend):
                    executable = work / backend
                    arguments = [compiler, "-std=c11", "-Wall", "-Wextra", "-Wno-unused-function",
                                 "-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
                    if backend == "usb_jtag":
                        arguments.append("-DCONFIG_DB_SERIAL_OPTION_JTAG=1")
                    subprocess.run(arguments + [str(source), "-o", str(executable)], env=env, check=True,
                                   capture_output=True, text=True, timeout=60)
                    result = subprocess.run([str(executable)], env=env, capture_output=True, text=True, timeout=10)
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
