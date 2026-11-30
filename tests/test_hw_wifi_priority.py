import os
import tempfile
import unittest

from tools.hw_wifi_priority import load_priority_config


class WifiPriorityConfigTests(unittest.TestCase):
    def _write_config(self, text):
        handle = tempfile.NamedTemporaryFile(mode="w", delete=False)
        self.addCleanup(lambda: os.unlink(handle.name))
        with handle:
            handle.write(text)
        return handle.name

    def test_station_order_and_timeout_are_preserved(self):
        path = self._write_config(
            "networks:\n"
            "  - ssid: preferred\n"
            "    password: 'testpass1'\n"
            "  - ssid: previous\n"
            "    password: 'testpass2'\n"
            "timeout: 20\n"
        )

        networks, timeout = load_priority_config(path)

        self.assertEqual(["preferred", "previous"], [item["ssid"] for item in networks])
        self.assertEqual(20, timeout)

    def test_short_password_is_rejected(self):
        path = self._write_config(
            "networks:\n"
            "  - ssid: preferred\n"
            "    password: short\n"
        )

        with self.assertRaisesRegex(ValueError, "invalid password"):
            load_priority_config(path)


if __name__ == "__main__":
    unittest.main()
