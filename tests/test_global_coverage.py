import json
from pathlib import Path

import pytest


def test_all_sampled_valid_poses_are_connected_through_verified_body_safe_edges():
    path=Path('/home/d223/carlaDT-service/runtime/global-route-coverage-20261210.json')
    if not path.exists():
        pytest.skip('Requires native HAUT coverage artifact')
    document=json.loads(path.read_text())
    assert document.get('map_hash')
    assert len(document['nodes'])>=400
    adjacency={i:set() for i in range(len(document['nodes']))}
    for edge in document['edges']:
        assert edge['rows']
        if len(edge['rows'])==1:
            a,b=document['nodes'][edge['a']],document['nodes'][edge['b']]
            assert abs(a[0]-b[0])+abs(a[1]-b[1])<1e-4
        adjacency[edge['a']].add(edge['b'])
        adjacency[edge['b']].add(edge['a'])
    seen,queue={0},[0]
    while queue:
        for child in adjacency[queue.pop()]-seen:
            seen.add(child)
            queue.append(child)
    assert len(seen)==len(adjacency)
    assert len(document['components'])==1
