PRAGMA foreign_keys=ON;
CREATE TABLE IF NOT EXISTS archive (
    digest TEXT PRIMARY KEY, imported TEXT NOT NULL, manifest TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS source (
    revision TEXT PRIMARY KEY, experiment TEXT NOT NULL, trial TEXT NOT NULL,
    path TEXT UNIQUE NOT NULL, digest TEXT NOT NULL, name TEXT NOT NULL, device TEXT NOT NULL,
    modified_utc TEXT, kind TEXT NOT NULL, hardware TEXT NOT NULL, software TEXT,
    git_commit TEXT, controller TEXT, model TEXT, calibration TEXT, suite TEXT,
    schema_version TEXT, evidence TEXT, quality TEXT, detail TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS membership (
    archive TEXT REFERENCES archive, revision TEXT REFERENCES source, PRIMARY KEY(archive,revision)
);
CREATE TABLE IF NOT EXISTS record (
    revision TEXT REFERENCES source, seq INTEGER, t_s REAL, event TEXT, state TEXT, observation TEXT,
    fault_flag INTEGER, row_json TEXT NOT NULL, derived_json TEXT NOT NULL, PRIMARY KEY(revision,seq)
);
CREATE TABLE IF NOT EXISTS registry (
    digest TEXT PRIMARY KEY, definition TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS content ON source(digest);
CREATE INDEX IF NOT EXISTS trials ON source(experiment,trial);
CREATE INDEX IF NOT EXISTS filters ON source(hardware,controller,software,suite);
CREATE INDEX IF NOT EXISTS samples ON record(revision,t_s);
CREATE VIEW IF NOT EXISTS duplicate_content AS SELECT digest,count(*) AS files FROM source GROUP BY digest HAVING count(*)>1;
CREATE VIEW IF NOT EXISTS events AS SELECT * FROM record WHERE fault_flag=1 OR observation IS NOT NULL;
PRAGMA user_version=1;
