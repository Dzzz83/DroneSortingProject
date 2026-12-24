CREATE TABLE experiments (experiment_id uuid PRIMARY KEY);

-- Only closed attempts enter history. Keep the original JSON number precision.
CREATE TABLE runs (
    run_id uuid PRIMARY KEY,
    experiment_id uuid NOT NULL REFERENCES experiments,
    stored_at timestamptz NOT NULL DEFAULT now(),
    digest text NOT NULL,
    configuration json NOT NULL,
    summary json NOT NULL,
    samples json,
    events json,
    samples_expired_at timestamptz,
    events_expired_at timestamptz,
    CHECK ((samples IS NULL) = (samples_expired_at IS NOT NULL)),
    CHECK ((events IS NULL) = (events_expired_at IS NOT NULL))
);
CREATE INDEX runs_by_experiment ON runs (experiment_id);
CREATE TABLE annotations (
    run_id uuid PRIMARY KEY REFERENCES runs,
    pinned boolean NOT NULL DEFAULT false,
    note text NOT NULL DEFAULT ''
);
