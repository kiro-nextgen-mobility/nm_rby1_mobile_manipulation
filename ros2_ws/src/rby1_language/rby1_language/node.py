"""Expose the existing bounded instruction parser without its task publishers."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rby1_interfaces.srv import ParseInstruction

from .backend.natural_language_task_parser import DEFAULT_OLLAMA_MODEL, NaturalLanguageTaskParser


class Language(Node):
    def __init__(self):
        super().__init__('rby1_language')
        parser = NaturalLanguageTaskParser.__new__(NaturalLanguageTaskParser)
        parser.model = self.declare_parameter('model', DEFAULT_OLLAMA_MODEL).value
        parser.ollama_url = self.declare_parameter('ollama_url', 'http://127.0.0.1:11434/api/chat').value
        parser.request_timeout_sec = 60.
        parser.max_query_length = 80
        self.parser = parser
        self.create_service(ParseInstruction, '/rby1/language/parse', self.parse)

    def parse(self, request, response):
        text = request.instruction.strip()
        if not request.task_id or not text or self.parser.contains_unresolved_reference(text):
            response.error_code = 'INVALID_GOAL'
            response.message = 'Task ID and explicit pick/place references are required'
            return response
        try:
            payload = self.parser.parse_with_ollama(text)
            ok, reason, pick, place = self.parser.validate_result(payload)
        except (OSError, ValueError, RuntimeError) as exc:
            response.error_code = 'NOT_READY'
            response.message = f'Parser backend unavailable: {exc}'
            return response
        response.success = ok
        response.pick_query = pick or ''
        response.place_query = place or ''
        response.error_code = '' if ok else ('NOT_READY' if payload is None else 'UNSUPPORTED_TASK')
        response.message = reason
        return response


def main():
    rclpy.init()
    node = Language()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
