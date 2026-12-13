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

"""
Numbers in Extract answers: always written with digits.

The STT writes small numbers as words ("six bags") and larger ones as digits ("40 bags"),
and a small model copies what it reads. Whoever uses the answer (a behaviour tree that checks
a quantity, for example) needs one form, so every Extract answer goes through here:

- number words become digits, in English and Spanish ("twenty-one" -> 21, "treinta y dos"
  -> 32, "a hundred and five" -> 105);
- if the category asks for a number ("number of bags", "how many", "age", "cantidad"...),
  the answer is only the number(s), without the words around them ("6 bags" -> 6), and only
  numbers that are in the sentence (a small model sometimes answers another one); when the
  model found none but the sentence has exactly one, that one is the answer.
"""

import re
import unicodedata

UNITS = {
    # English
    'zero': 0, 'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6, 'seven': 7,
    'eight': 8, 'nine': 9, 'ten': 10, 'eleven': 11, 'twelve': 12, 'thirteen': 13,
    'fourteen': 14, 'fifteen': 15, 'sixteen': 16, 'seventeen': 17, 'eighteen': 18,
    'nineteen': 19,
    # Spanish (written without accents: see _plain)
    'cero': 0, 'uno': 1, 'una': 1, 'un': 1, 'dos': 2, 'tres': 3, 'cuatro': 4, 'cinco': 5,
    'seis': 6, 'siete': 7, 'ocho': 8, 'nueve': 9, 'diez': 10, 'once': 11, 'doce': 12,
    'trece': 13, 'catorce': 14, 'quince': 15, 'dieciseis': 16, 'diecisiete': 17,
    'dieciocho': 18, 'diecinueve': 19, 'veintiuno': 21, 'veintiun': 21, 'veintiuna': 21,
    'veintidos': 22, 'veintitres': 23, 'veinticuatro': 24, 'veinticinco': 25,
    'veintiseis': 26, 'veintisiete': 27, 'veintiocho': 28, 'veintinueve': 29,
}
TENS = {
    'twenty': 20, 'thirty': 30, 'forty': 40, 'fourty': 40, 'fifty': 50, 'sixty': 60,
    'seventy': 70, 'eighty': 80, 'ninety': 90,
    'veinte': 20, 'treinta': 30, 'cuarenta': 40, 'cincuenta': 50, 'sesenta': 60,
    'setenta': 70, 'ochenta': 80, 'noventa': 90,
}
HUNDREDS = {
    'cien': 100, 'ciento': 100, 'doscientos': 200, 'doscientas': 200, 'trescientos': 300,
    'trescientas': 300, 'cuatrocientos': 400, 'cuatrocientas': 400, 'quinientos': 500,
    'quinientas': 500, 'seiscientos': 600, 'seiscientas': 600, 'setecientos': 700,
    'setecientas': 700, 'ochocientos': 800, 'ochocientas': 800, 'novecientos': 900,
    'novecientas': 900,
}
SCALES = {'hundred': 100, 'thousand': 1000, 'mil': 1000}
# Words that join the parts of one number: "a hundred AND five", "treinta Y dos"
JOINERS = {'and', 'y'}
# "a" / "an" only count before a scale: "a hundred", "a thousand"
ARTICLES = {'a', 'an'}
# Alone, "one" / "un" / "una" / "uno" are often a pronoun or an article ("the red one", "no
# one", "una cerveza"): they become 1 only when a number is asked for, or inside a longer
# number ("twenty-one", "one hundred")
PRONOUN_LIKE = {'one', 'un', 'una', 'uno'}

# A category asks for a number when it names one ("number of bags", "room number", "how
# many", "age"), but not a code that only contains digits ("number plate", "matricula")
NUMERIC_CATEGORY = re.compile(
    r'\b(numbers?(?! plates?\b)|how many|how much|quantity|quantities|amount|count|age|'
    r'digits?|cantidad(es)?|numeros?|cuant[oa]s?|edad)\b')

TOKEN = re.compile(r'\d+(?:[.,]\d+)?|[^\W\d_]+(?:-[^\W\d_]+)*|\S', re.UNICODE)


def _plain(word):
    """Lowercase without accents: 'dieciséis' -> 'dieciseis'."""
    word = unicodedata.normalize('NFD', word.lower())
    return ''.join(c for c in word if unicodedata.category(c) != 'Mn')


def _is_number_word(word):
    w = _plain(word)
    if '-' in w:    # "twenty-one", "forty-five"
        return all(_is_number_word(p) for p in w.split('-'))
    return w in UNITS or w in TENS or w in HUNDREDS or w in SCALES


def _value(words):
    """Integer value of a run of number words (joiners and articles included), or None."""
    total, current, seen = 0, 0, False
    for word in words:
        w = _plain(word)
        if w in JOINERS or w in ARTICLES:
            if w in ARTICLES:
                current = current or 1
            continue
        for part in w.split('-'):
            if part in UNITS:
                current += UNITS[part]
            elif part in TENS:
                current += TENS[part]
            elif part in HUNDREDS:
                current += HUNDREDS[part]
            elif part in SCALES:
                scale = SCALES[part]
                if scale == 100:
                    current = (current or 1) * 100
                else:
                    total += (current or 1) * scale
                    current = 0
            else:
                return None
            seen = True
    return total + current if seen else None


def words_to_digits(text, lone_one=False):
    """
    Every run of number words becomes its digits; the rest of the text stays as it is.

    A lone "one" / "un" / "una" / "uno" becomes 1 only with lone_one (see PRONOUN_LIKE).
    """
    tokens = [(m.group(0), m.start(), m.end()) for m in TOKEN.finditer(text or '')]
    out, last, i = [], 0, 0
    while i < len(tokens):
        word = tokens[i][0]
        starts_run = _is_number_word(word) or (
            _plain(word) in ARTICLES and i + 1 < len(tokens)
            and _plain(tokens[i + 1][0]) in SCALES)
        if not starts_run:
            i += 1
            continue
        j = i + 1      # extend the run: number words, with joiners/articles between them
        while j < len(tokens):
            w = _plain(tokens[j][0])
            if _is_number_word(w):
                j += 1
            elif (w in JOINERS or w in ARTICLES) and j + 1 < len(tokens) \
                    and _is_number_word(tokens[j + 1][0]) and j > i:
                j += 2
            else:
                break
        run = [t[0] for t in tokens[i:j]]
        if len(run) == 1 and _plain(run[0]) in PRONOUN_LIKE and not lone_one:
            i = j
            continue
        value = _value(run)
        if value is None:
            i += 1
            continue
        out.append(text[last:tokens[i][1]])
        out.append(str(value))
        last = tokens[j - 1][2]
        i = j
    out.append(text[last:])
    return ''.join(out)


def numbers_in(text):
    """Return the numbers of a text, as digits, in order: 'forty bags, six' -> ['40', '6']."""
    return re.findall(r'\d+(?:[.,]\d+)?', words_to_digits(text, lone_one=True))


def is_numeric_category(interest):
    """Tell whether the category asks for a number: 'number of bags', 'how many', 'edad'..."""
    return bool(NUMERIC_CATEGORY.search(_plain(interest or '')))


def normalize_extracted(answer, interest='', text=''):
    """
    Return an Extract answer with its numbers as digits.

    answer is the cleaned answer ('a;b' or 'NONE'), interest the category asked for and text
    the sentence the person said.
    """
    if answer.startswith('ERROR'):
        return answer
    if is_numeric_category(interest):
        found = [] if answer == 'NONE' else numbers_in(answer)
        in_text = numbers_in(text) if text else None
        if in_text is not None:
            # only numbers that the person said: a small model may answer one that is not there
            found = [n for n in found if n in in_text]
            if not found and len(in_text) == 1:
                found = in_text
        return ';'.join(found) if found else 'NONE'
    if answer == 'NONE':
        return answer
    return ';'.join(words_to_digits(v) for v in answer.split(';'))
