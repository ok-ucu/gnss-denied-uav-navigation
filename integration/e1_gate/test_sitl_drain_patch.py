"""Compile the actual drain patch bodies against an injectable filesystem."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

PATCH = Path(__file__).resolve().parents[1] / 'linux_gpu/SITL_LOG_DRAIN_ON_EXIT.patch'

HARNESS = r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/types.h>

static std::string mode;
static unsigned writes, syncs, closes;
struct Filesystem {
    ssize_t write(int, const uint8_t *, uint32_t length) {
        ++writes;
        if (mode == "write_error" && writes == 2) return -1;
        if (mode == "zero_write") return 0;
        return std::min(length, uint32_t{2});
    }
    int fsync(int) { ++syncs; return mode == "sync_error" ? -1 : 0; }
    int close(int) { ++closes; return mode == "close_error" ? -1 : 0; }
};
namespace AP {
Filesystem fs;
Filesystem &FS() { return fs; }
}
struct Semaphore {
    void take_blocking() { assert(!held); held = true; }
    void give() { assert(held); held = false; }
    bool held = false;
};
struct Buffer {
    uint32_t size = 5;
    uint8_t contents[5]{};
    uint32_t available() const { return size; }
    const uint8_t *readptr(uint32_t &count) const {
        count = size;
        return mode == "invalid_buffer" ? nullptr : contents;
    }
    void advance(uint32_t count) { assert(count <= size); size -= count; }
};
struct Backend {
    virtual int64_t drain_on_exit() { return -1; }
};
struct AP_Logger_File : Backend {
    int64_t drain_on_exit() override;
    Semaphore write_fd_semaphore;
    Buffer _writebuf;
    int _write_fd = 3;
    uint32_t _write_offset = 0;
};
struct AP_Logger {
    int64_t drain_on_exit();
    unsigned _next_backend = 1;
    Backend *backends[1]{};
    static AP_Logger *instance;
    static AP_Logger *get_singleton() { return instance; }
};
AP_Logger *AP_Logger::instance;
static AP_Logger_File file;
static void check_cleanup() {
    assert(!file.write_fd_semaphore.held);
    if (mode != "no_backend" && mode != "no_fd") {
        assert(syncs == 1 && closes == 1 && file._write_fd == -1);
    }
    if (mode == "ok") assert(writes == 3 && file._writebuf.available() == 0);
    if (mode == "empty") assert(writes == 0 && file._writebuf.available() == 0);
    if (mode == "write_error") assert(writes == 2 && file._writebuf.available() == 3);
}
'''


@unittest.skipUnless(shutil.which('c++'), 'C++ compiler required for firmware patch test')
class FirmwareDrainPatchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        added = '\n'.join(line[1:] for line in PATCH.read_text().splitlines()
                          if line.startswith('+') and not line.startswith('+++'))
        methods = []
        for name in ('AP_Logger_File::drain_on_exit', 'AP_Logger::drain_on_exit'):
            methods.append(re.search(r'int64_t ' + name + r'\(void\)\s*\{.*?^\}',
                                     added, re.M | re.S).group())
        hal = re.search(r'#if HAL_LOGGING_ENABLED\n.*?^#endif', added, re.M | re.S).group()
        harness = HARNESS + '\n'.join(methods) + r'''
int main(int argc, char **argv) {
    assert(argc == 2);
    mode = argv[1];
    AP_Logger logger_instance;
    logger_instance.backends[0] = &file;
    AP_Logger::instance = &logger_instance;
    if (mode == "no_backend") logger_instance._next_backend = 0;
    if (mode == "no_fd") file._write_fd = -1;
    if (mode == "empty") file._writebuf.size = 0;
    std::atexit(check_cleanup);
#define HAL_LOGGING_ENABLED 1
''' + hal + '\nreturn 0;\n}\n'
        directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        source = Path(directory.name) / 'drain.cpp'
        cls.binary = source.with_name('drain')
        source.write_text(harness)
        subprocess.run(['c++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        str(source), '-o', str(cls.binary)], check=True)

    def test_clean_drain_and_empty_open_file(self):
        for mode, count in (('ok', 5), ('empty', 0)):
            with self.subTest(mode=mode):
                result = subprocess.run([self.binary, mode], capture_output=True, text=True, timeout=5)
                self.assertEqual((result.returncode, result.stderr),
                                 (0, f'Logger drained on exit: {count} bytes\n'))

    def test_no_success_marker_on_drain_failure(self):
        for mode in ('write_error', 'zero_write', 'invalid_buffer', 'sync_error',
                     'close_error', 'no_fd', 'no_backend'):
            with self.subTest(mode=mode):
                result = subprocess.run([self.binary, mode], capture_output=True, text=True, timeout=5)
                self.assertEqual((result.returncode, result.stderr),
                                 (1, 'Logger drain failed on exit\n'))


if __name__ == '__main__':
    unittest.main()
