import os

import yaml

ITEMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'items.yaml')


def test_items_yaml():
    with open(ITEMS, encoding='utf-8') as f:
        items = yaml.safe_load(f)['items']
    assert len(items) == 6
    colors = {i['color'] for i in items}
    assert colors == {'red', 'orange', 'yellow', 'green', 'blue', 'purple'}
    for i in items:
        assert {'id', 'name', 'color', 'x', 'y'} <= i.keys()