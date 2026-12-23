def pytest_configure(config):
    config.addinivalue_line("markers", "slow: pairwise interference check (about 7 min on a desktop)")
