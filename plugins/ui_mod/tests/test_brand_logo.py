"""Which logo a car gets: its own make from the fingerprint, else opendbc's brand, else none."""
import importlib.util
import json
import os
import subprocess
import types

import pytest

_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_REPO = os.path.dirname(os.path.dirname(_DIR))
LOGO_DIRS = [os.path.join(_REPO, 'logos', d) for d in ('icons', 'emblems')]
_CATPILOT = os.path.join(os.path.dirname(_REPO), 'catpilot')
_CATPILOT_PY = os.path.join(_CATPILOT, '.venv', 'bin', 'python')

_spec = importlib.util.spec_from_file_location('brand_logo_under_test', os.path.join(_DIR, 'brand_logo.py'))
_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mod)
logo_name = _mod.logo_name


def _cp(fingerprint, brand):
  return types.SimpleNamespace(carFingerprint=fingerprint, brand=brand)


@pytest.mark.parametrize('logo_dir', LOGO_DIRS, ids=['icons', 'emblems'])
@pytest.mark.parametrize('fingerprint, brand, logo', [
  ('BMW_E90', 'bmw', 'bmw'),
  ('CHEVROLET_BOLT_EUV', 'gm', 'chevrolet'),
  ('PSA_PEUGEOT_208', 'psa', 'peugeot'),
  ('KIA_EV6', 'hyundai', 'kia'),
  ('ACURA_RDX_3G', 'honda', 'acura'),
  ('AUDI_A3_MK3', 'volkswagen', 'audi'),
  ('JEEP_GRAND_CHEROKEE', 'chrysler', 'jeep'),
  ('RAM_1500_5TH_GEN', 'chrysler', 'ram'),
  ('TOYOTA_COROLLA_TSS2', 'toyota', 'toyota'),
  ('LEXUS_ES_TSS2', 'toyota', 'toyota'),         # no artwork of its own: the brand's
  ('GENESIS_G70', 'hyundai', 'hyundai'),
  ('CADILLAC_ESCALADE', 'gm', None),             # neither: no badge, not a wrong one
  ('GMC_ACADIA', 'gm', None),
  ('BUICK_REGAL', 'gm', None),
  ('HOLDEN_ASTRA', 'gm', None),
  ('MOCK', 'mock', None),
  ('', 'bmw', 'bmw'),
  ('', '', None),
])
def test_logo_for_fingerprint(logo_dir, fingerprint, brand, logo):
  assert logo_name(_cp(fingerprint, brand), logo_dir) == logo


def test_first_matching_token_wins(tmp_path):
  for name in ('peugeot', 'citroen', 'psa'):
    (tmp_path / f'{name}.png').write_bytes(b'')
  assert logo_name(_cp('X_PEUGEOT_CITROEN', 'psa'), str(tmp_path)) == 'peugeot'


def test_missing_logo_dir_or_fields_is_no_logo(tmp_path):
  assert logo_name(_cp('BMW_E90', 'bmw'), str(tmp_path / 'absent')) is None
  assert logo_name(types.SimpleNamespace(), LOGO_DIRS[0]) is None


@pytest.mark.parametrize('source', ['brand_emblem.py', 'driving_panel.py', 'drive_stats.py'])
def test_every_logo_user_goes_through_the_helper(source):
  with open(os.path.join(_DIR, source)) as f:
    src = f.read()
  assert 'logo_name(' in src and "f'{brand}.png'" not in src


_ALL_PLATFORMS = """
import json
from opendbc.car.values import PLATFORMS
from opendbc.car.car_helpers import interfaces
print('RESULT ' + json.dumps([[str(p), interfaces[p].__module__.split('.')[-2]] for p in PLATFORMS]))
"""


def test_every_opendbc_platform_resolves():
  """All platforms of the sibling catpilot's opendbc, listed in a subprocess: this suite stubs opendbc."""
  if not os.path.isfile(_CATPILOT_PY):
    pytest.skip('sibling catpilot venv not found')
  p = subprocess.run([_CATPILOT_PY, '-c', _ALL_PLATFORMS], capture_output=True, text=True, timeout=120,
                     env={**os.environ, 'PYTHONPATH': _CATPILOT}, cwd=_CATPILOT)
  line = next((ln for ln in p.stdout.splitlines() if ln.startswith('RESULT ')), None)
  if line is None:
    pytest.skip('opendbc not importable: ' + p.stderr[-300:])
  platforms = json.loads(line[len('RESULT '):])
  assert len(platforms) > 200
  no_logo = set()
  for fingerprint, brand in platforms:
    for logo_dir in LOGO_DIRS:
      name = logo_name(_cp(fingerprint, brand), logo_dir)
      assert name is None or os.path.isfile(os.path.join(logo_dir, f'{name}.png')), fingerprint
      if name is None:
        no_logo.add(fingerprint.split('_')[0])
  assert no_logo == {'BUICK', 'BYD', 'CADILLAC', 'COMMA', 'GMC', 'HOLDEN', 'MG', 'MOCK', 'RIVIAN'}
