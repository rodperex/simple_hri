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

"""Prompts shared by every Extract and Yes/No backend, so that all of them ask the same."""

import os
import re

from ament_index_python import get_package_share_directory
from simple_hri import spoken_numbers
import yaml

# Default prompts file (in params/): system prompt and user message of each service
PROMPT_FILE = 'prompts_es.yaml'

# Reasoning models (qwen3, deepseek-r1...) may return their thoughts in the answer
THINK_RE = re.compile(r'<think>.*?</think>', re.DOTALL)


def resolve_prompt_path(prompt_file):
    """Absolute paths are used as is; other names are looked up in the package params/."""
    if os.path.isabs(prompt_file):
        return prompt_file
    return os.path.join(get_package_share_directory('simple_hri'), 'params', prompt_file)


class Prompt:
    """Prompt of one service: system instructions and template of the user message."""

    def __init__(self, path, system, user, clean_text=None):
        self.path = path
        self.system = system
        self.template = user
        self.clean_text = clean_text  # Applied to the text of each request, if given

    def user(self, **fields):
        """User message of a request, e.g. prompt.user(interest='bebida', text='...')."""
        if self.clean_text and 'text' in fields:
            fields['text'] = self.clean_text(fields['text'])
        return self.template.format(**fields)


def clean_yesno_text(text):
    """
    Write an answer as the models classify it best: lowercase, without a final '.' or '!'.

    The STT writes "Estoy de puta madre.", and Qwen2.5-1.5B answered NO to it but YES to
    "estoy de puta madre". Extract does not do this: it must copy the values as they are.
    """
    return (text or '').strip().rstrip('.!').strip().lower()


def load_prompt(prompt_file, service):
    """Load the prompt of a service ('extract' or 'yesno') from a prompts YAML file."""
    path = resolve_prompt_path(prompt_file)
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    try:
        system = data[service]['system'].strip()
        user = data[service]['user'].strip()
    except (KeyError, TypeError, AttributeError):
        raise ValueError(f"{path} needs '{service}: {{system: ..., user: ...}}'")
    return Prompt(path, system, user, clean_yesno_text if service == 'yesno' else None)


def clean_answer(answer):
    """Remove reasoning, surrounding quotes and an echoed '->' from a model answer."""
    answer = THINK_RE.sub('', answer or '').strip()
    # Some models repeat the end of the request ("... -> coca cola")
    if '->' in answer:
        answer = answer.rsplit('->', 1)[1]
    return answer.strip().strip('"\'`').strip()


def clean_extracted(answer, interest='', text=''):
    """
    Clean an Extract answer: NONE if the model returned nothing; numbers always as digits.

    interest and text are the category and the sentence of the request: if the category asks
    for a number, the answer is only the number (see spoken_numbers.normalize_extracted).
    """
    answer = clean_answer(answer)
    if not answer or answer.upper().startswith('NONE'):
        answer = 'NONE'
    else:
        # One value per line or with spaces after ';' -> 'a;b'
        answer = ';'.join(v.strip() for v in re.split(r'[;\n]', answer) if v.strip())
    return spoken_numbers.normalize_extracted(answer, interest, text)


# An answer that opens with a bare yes or no ("No, thank you", "Yes.", "no"): the person said it
LEADING_YESNO = re.compile(
    r'^\s*(yes|yeah|yep|no|nope|s[ií])\s*([,.;!]|$)', re.IGNORECASE)


def parse_yesno(answer, text=''):
    """
    Map a Yes/No answer of a model to YES, NO or UNKNOWN.

    text is what the person said: if the model doubts (UNKNOWN) but the answer opens with a bare
    "yes" or "no" ("No, not now", "Yes."), that word decides. "No sé" or "no idea" do not open
    with a bare "no" (no comma or full stop after it), so the model still decides them.
    """
    word = re.sub(r'[^A-ZÁÉÍÓÚÑ]', ' ', clean_answer(answer).upper()).split()
    result = 'UNKNOWN'
    if word and word[0] in ('YES', 'SÍ', 'SI'):
        result = 'YES'
    elif word and word[0] == 'NO':
        result = 'NO'
    if result == 'UNKNOWN' and text:
        lead = LEADING_YESNO.match(text)
        if lead:
            result = 'NO' if lead.group(1).lower() in ('no', 'nope') else 'YES'
    return result
