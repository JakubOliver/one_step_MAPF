-- Apply once to the dedicated application database with a migration account.
CREATE TABLE algorithm_runs (
    id CHAR(36) CHARACTER SET ascii COLLATE ascii_bin NOT NULL PRIMARY KEY,
    payload_sha256 CHAR(64) CHARACTER SET ascii COLLATE ascii_bin NOT NULL,
    algorithm VARCHAR(128) NOT NULL,
    map_name VARCHAR(512) NOT NULL,
    scenario_name VARCHAR(512) NOT NULL,
    agent_count INT UNSIGNED NOT NULL,
    status VARCHAR(32) CHARACTER SET ascii COLLATE ascii_bin NOT NULL,
    git_commit VARCHAR(64) CHARACTER SET ascii COLLATE ascii_bin NULL,
    elapsed_ms DOUBLE NULL,
    started_at DATETIME(6) NULL,
    parameters JSON NULL,
    metadata JSON NOT NULL,
    created_at TIMESTAMP(6) NOT NULL DEFAULT CURRENT_TIMESTAMP(6),
    INDEX idx_algorithm_status (algorithm, status),
    INDEX idx_commit (git_commit),
    INDEX idx_created_at (created_at)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4;
