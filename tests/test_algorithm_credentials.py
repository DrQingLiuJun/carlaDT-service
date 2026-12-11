from backend import algorithms


def test_ssh_deployment_requires_explicit_password(monkeypatch):
    monkeypatch.setattr(algorithms, 'CAR_PASSWORD', '')
    result = algorithms._ssh('192.0.2.1', 'true')

    assert result['ok'] is False
    assert result['code'] == 2
    assert result['err'] == 'CARLADT_CAR_PASSWORD is not configured'
