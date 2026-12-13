# Copyright 2026 Rodrigo Pérez-Rodríguez
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The answers of the models, cleaned as every backend returns them (simple_hri/prompts.py)."""

import pytest

from simple_hri.prompts import clean_extracted, parse_yesno


@pytest.mark.parametrize('answer, interest, text, expected', [
    ('"six bags"', 'number of bags', 'Sorry, six bags.', '6'),
    ('60', 'number', '40 bags.', '40'),
    ('NONE', 'number of bags', 'I am not sure, quite a lot.', 'NONE'),
    ('beer\nwater', 'drink', 'a beer and a water', 'beer;water'),
    ('-> Mary Jane', 'name', "hi, I'm Mary Jane", 'Mary Jane'),
    ('', 'food', 'nothing', 'NONE'),
])
def test_clean_extracted(answer, interest, text, expected):
    assert clean_extracted(answer, interest, text) == expected


@pytest.mark.parametrize('answer, text, expected', [
    ('YES', 'Yes, please.', 'YES'),
    ('NO', 'No, thank you.', 'NO'),
    # the model doubts, the person opened with a bare yes or no
    ('UNKNOWN', 'No, not no.', 'NO'),
    ('UNKNOWN', 'Yes.', 'YES'),
    ('UNKNOWN', 'sí, claro', 'YES'),
    ('UNKNOWN', 'no', 'NO'),
    # not a bare yes or no: the model decides
    ('UNKNOWN', 'No sé', 'UNKNOWN'),
    ('UNKNOWN', 'no idea', 'UNKNOWN'),
    ('UNKNOWN', 'I am not sure', 'UNKNOWN'),
    # the model's word stays when it has one
    ('NO', 'Yes, but I am tired', 'NO'),
    ('UNKNOWN', '', 'UNKNOWN'),
])
def test_parse_yesno(answer, text, expected):
    assert parse_yesno(answer, text) == expected
