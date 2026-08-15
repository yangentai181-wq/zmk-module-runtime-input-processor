import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
PROTO = ROOT / "proto/cormoran/rip/custom.proto"
HANDLER = ROOT / "src/studio/custom_handler.c"


class GetInputProcessorContractTest(unittest.TestCase):
    def test_get_response_marks_and_populates_the_processor(self) -> None:
        proto = PROTO.read_text()
        handler = HANDLER.read_text()

        message = re.search(
            r"message InputProcessorInfo \{(?P<body>.*?)\n\}",
            proto,
            re.DOTALL,
        )
        self.assertIsNotNone(message)
        fields = re.findall(
            r"^\s*(?:bool|int32|string|uint32|AxisSnapMode)\s+(\w+)\s*=",
            message.group("body"),
            re.MULTILINE,
        )

        function = re.search(
            r"static int handle_get_input_processor\([^;]+?\) \{.*?\n\}",
            handler,
            re.DOTALL,
        )
        self.assertIsNotNone(function)
        body = function.group(0)

        self.assertIn("result.has_processor = true;", body)
        for field in fields:
            if field == "name":
                self.assertIn("strncpy(result.processor.name", body)
            else:
                self.assertRegex(body, rf"result\.processor\.{field}\s*=", field)

    def test_xy_swap_dispatch_does_not_fall_through_to_x_invert(self) -> None:
        handler = HANDLER.read_text()
        dispatch = re.search(
            r"case cormoran_rip_Request_set_xy_swap_enabled_tag:(?P<body>.*?)"
            r"case cormoran_rip_Request_set_x_invert_tag:",
            handler,
            re.DOTALL,
        )
        self.assertIsNotNone(dispatch)
        self.assertRegex(dispatch.group("body"), r"\bbreak\s*;")


if __name__ == "__main__":
    unittest.main()
