"""The catalog names a model it lists, even when the model's stored model_info.json is stale."""
import json

import pytest

from plugins.model_selector.model_swapper import ModelSwapper, ModelType


@pytest.fixture
def swapper(tmp_path, monkeypatch):
  sw = ModelSwapper(ModelType.DRIVING)
  monkeypatch.setattr(sw, 'models_dir', tmp_path)
  return sw


def _model(dirpath, model_id, info, onnx_files):
  d = dirpath / model_id
  d.mkdir()
  (d / 'model_info.json').write_text(json.dumps(info))
  for f in onnx_files:
    (d / f).write_bytes(b'x')


def test_stale_stock_name_is_replaced_by_the_catalog_name(swapper, tmp_path):
  _model(tmp_path, 'stock_1.0', {'name': 'Release default', 'date': '2026-11-25'}, swapper.onnx_files)
  m = {x['id']: x for x in swapper.list_models()}['stock_1.0']
  assert m['name'] == 'Scarab Model (model rename)'
  assert m['date'] == '2026-12-15'


def test_model_not_in_catalog_keeps_its_own_name(swapper, tmp_path):
  _model(tmp_path, 'some_old_model_abc', {'name': 'Old Model', 'date': '2025-01-01'}, swapper.onnx_files)
  m = {x['id']: x for x in swapper.list_models()}['some_old_model_abc']
  assert (m['name'], m['date']) == ('Old Model', '2025-01-01')


def test_catalog_label_is_empty_for_unknown_ids(swapper):
  assert swapper.catalog_label('nope') == {}
