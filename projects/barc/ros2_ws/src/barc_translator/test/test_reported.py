# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the node has reported is kept per kind: a text may equal a language code.

The node logs each unknown language and each unknown text once. A text that is
the same string as a language code already reported is still a text not yet
reported. The node is built without spin and ~/translate is called by hand, in
a domain of its own so that no node of the live graph is touched.
"""

from types import SimpleNamespace

import pytest
import rclpy

from barc_translator.translator_node import TranslatorNode


ISOLATED_DOMAIN = 110


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = TranslatorNode()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_a_text_equal_to_a_reported_language_is_still_reported(node):
    node._srv_translate(SimpleNamespace(language="zz", texts=[]),
                        SimpleNamespace())
    assert node._reported_languages == {"zz"}

    node._srv_translate(SimpleNamespace(language="es", texts=["zz"]),
                        SimpleNamespace())
    assert node._reported_texts == {"zz"}
