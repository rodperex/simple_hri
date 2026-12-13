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

"""Numbers in Extract answers are always digits (simple_hri/spoken_numbers.py)."""

import pytest

from simple_hri import spoken_numbers
from simple_hri.spoken_numbers import normalize_extracted, numbers_in, words_to_digits


@pytest.mark.parametrize('text, expected', [
    ('six bags', '6 bags'),
    ('Sorry, six bags.', 'Sorry, 6 bags.'),
    ('forty bags', '40 bags'),
    ('Forty-two', '42'),
    ('twenty one people', '21 people'),
    ('a hundred and five', '105'),
    ('one hundred', '100'),
    ('two thousand and twelve', '2012'),
    ('twelve', '12'),
    ('40 bags', '40 bags'),
    ('seis bolsas', '6 bolsas'),
    ('treinta y dos', '32'),
    ('dieciséis años', '16 años'),
    ('veintidós', '22'),
    ('ciento cinco', '105'),
    ('doscientos treinta y cuatro', '234'),
    ('dos mil', '2000'),
])
def test_words_to_digits(text, expected):
    assert words_to_digits(text) == expected


@pytest.mark.parametrize('text', [
    'the red one', 'no one came', 'una cerveza', 'un café con leche', 'Mary Jane',
    'kitchen and bedroom', 'and', 'a',
])
def test_lone_one_and_plain_words_stay(text):
    assert words_to_digits(text) == text


def test_lone_one_counts_when_a_number_is_asked_for():
    assert numbers_in('just one, please') == ['1']
    assert numbers_in('una bolsa') == ['1']


def test_numbers_in_order():
    assert numbers_in('Forty bags, sorry, six') == ['40', '6']
    assert numbers_in('I am fine') == []


@pytest.mark.parametrize('interest', [
    'number of bags', 'Number', 'how many bags', 'quantity', 'amount of water', 'age',
    'número de bolsas', 'cuántas bolsas', 'cantidad', 'edad', 'number of minutes',
    'room number', 'number of pupils'])
def test_numeric_categories(interest):
    assert spoken_numbers.is_numeric_category(interest)


@pytest.mark.parametrize('interest', ['name', 'drink', 'room', 'object', 'bebida', 'nombre',
                                      'number plate', 'car number plate', 'bay letter'])
def test_other_categories(interest):
    assert not spoken_numbers.is_numeric_category(interest)


@pytest.mark.parametrize('answer, interest, text, expected', [
    # the case seen in a rehearsal: the model copied 'six bags'
    ('six bags', 'number of bags', 'Sorry, six bags.', '6'),
    ('40', 'number of bags', '40 bags', '40'),
    ('6 bags', 'number of bags', 'Six bags, please.', '6'),
    ('six', 'how many', 'six', '6'),
    # the model found nothing, the sentence has one number: that one
    ('NONE', 'number of bags', 'Sorry, six bags.', '6'),
    ('bags', 'number of bags', 'Six bags, please.', '6'),
    # nothing, or two numbers in the sentence: the model's answer decides
    ('NONE', 'number of bags', 'I do not know', 'NONE'),
    ('NONE', 'number of bags', 'forty, no, six', 'NONE'),
    ('6', 'number of bags', 'forty, no, six', '6'),
    ('seis bolsas', 'número de bolsas', 'perdón, seis bolsas', '6'),
    # other categories: values kept, number words as digits
    ('coffee with milk', 'drink', 'a coffee with milk', 'coffee with milk'),
    ('room nine', 'room', 'go to room nine', 'room 9'),
    ('beer;water', 'drink', 'a beer and a water', 'beer;water'),
    ('NONE', 'food', 'I am very tired', 'NONE'),
    ('ERROR: timeout', 'number of bags', 'six', 'ERROR: timeout'),
    ('AB 123 CD', 'number plate', 'it is AB 123 CD', 'AB 123 CD'),
    ('ten', 'number of minutes', 'ten minutes, please', '10'),
    # a number the person did not say (seen with Qwen2.5-1.5B: '40 bags.' -> 60)
    ('60', 'number', '40 bags.', '40'),
    ('60', 'number', 'forty, no, six', 'NONE'),
    ('6', 'number', '', '6'),
])
def test_normalize_extracted(answer, interest, text, expected):
    assert normalize_extracted(answer, interest, text) == expected
