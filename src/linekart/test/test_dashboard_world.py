"""The bridge must receive the launched map, even for a reused world name."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

from linekart.dashboard_world import world_message


def test_world_snapshot(tmp_path):
    path = tmp_path / 'test.world'
    path.write_text('''<sdf version="1.8"><world name="empty">
        <plugin name="private" filename="hidden"><setting>secret</setting></plugin>
        <model name="room"><pose degrees="true">2 3 0 0 0 90</pose>
          <link name="wall"><visual name="column"><geometry>
            <cylinder><radius>1</radius><length>2</length></cylinder>
          </geometry></visual></link>
        </model></world></sdf>''')
    message = world_message(path)
    payload = json.loads(message.data)
    assert payload['name'] == path.name
    assert 'plugin' not in message.data
    assert 'secret' not in message.data
    assert str(tmp_path) not in message.data
    root = ET.fromstring(payload['sdf'])
    assert root.find('world/model/pose').get('degrees') == 'true'
    assert root.findtext('.//cylinder/radius') == '1'
    path.write_text(path.read_text().replace('<radius>1', '<radius>3'))
    assert '<radius>3</radius>' in world_message(path).data


def test_workspace_worlds():
    worlds = Path(__file__).parents[1] / 'worlds'
    for path in worlds.glob('*.sdf'):
        source = ET.parse(path)
        snapshot = ET.fromstring(json.loads(world_message(path).data)['sdf'])
        for tag in ('visual', 'pose', 'box', 'cylinder'):
            assert len(snapshot.findall('.//' + tag)) == len(
                source.findall('.//model//' + tag))
