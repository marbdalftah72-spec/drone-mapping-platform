"""SQLite persistence for projects, missions and telemetry summaries."""
from __future__ import annotations

import json
import sqlite3
from pathlib import Path
from typing import Any

from .mission import Mission
from .models import Project, _now

_SCHEMA = """
CREATE TABLE IF NOT EXISTS projects (
    id TEXT PRIMARY KEY, name TEXT NOT NULL, description TEXT DEFAULT '',
    tags TEXT DEFAULT '[]', created_at TEXT, updated_at TEXT
);
CREATE TABLE IF NOT EXISTS missions (
    id TEXT PRIMARY KEY, project_id TEXT, name TEXT NOT NULL,
    status TEXT DEFAULT 'draft', payload TEXT NOT NULL, created_at TEXT,
    FOREIGN KEY (project_id) REFERENCES projects(id)
);
CREATE TABLE IF NOT EXISTS telemetry_logs (
    id INTEGER PRIMARY KEY AUTOINCREMENT, mission_id TEXT,
    source TEXT, summary TEXT, imported_at TEXT
);
CREATE INDEX IF NOT EXISTS idx_missions_project ON missions(project_id);
"""


class ProjectStore:
    """Small repository over sqlite3. Use ':memory:' for ephemeral stores."""

    def __init__(self, path: str | Path = ":memory:") -> None:
        self.path = str(path)
        self._conn = sqlite3.connect(self.path)
        self._conn.row_factory = sqlite3.Row
        self._conn.executescript(_SCHEMA)
        self._conn.commit()

    def close(self) -> None:
        self._conn.close()

    def __enter__(self) -> "ProjectStore":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    # -- projects ---------------------------------------------------------
    def save_project(self, project: Project) -> Project:
        project.touch()
        self._conn.execute(
            "INSERT INTO projects (id, name, description, tags, created_at, updated_at)"
            " VALUES (?, ?, ?, ?, ?, ?)"
            " ON CONFLICT(id) DO UPDATE SET name=excluded.name,"
            " description=excluded.description, tags=excluded.tags,"
            " updated_at=excluded.updated_at",
            (project.id, project.name, project.description,
             json.dumps(project.tags), project.created_at, project.updated_at))
        self._conn.commit()
        return project

    def get_project(self, project_id: str) -> Project | None:
        row = self._conn.execute("SELECT * FROM projects WHERE id = ?",
                                 (project_id,)).fetchone()
        return self._row_to_project(row) if row else None

    def list_projects(self, search: str | None = None) -> list[Project]:
        if search:
            rows = self._conn.execute(
                "SELECT * FROM projects WHERE name LIKE ? ORDER BY created_at",
                (f"%{search}%",)).fetchall()
        else:
            rows = self._conn.execute(
                "SELECT * FROM projects ORDER BY created_at").fetchall()
        return [self._row_to_project(row) for row in rows]

    def delete_project(self, project_id: str, cascade: bool = False) -> bool:
        if cascade:
            self._conn.execute("DELETE FROM missions WHERE project_id = ?", (project_id,))
        cursor = self._conn.execute("DELETE FROM projects WHERE id = ?", (project_id,))
        self._conn.commit()
        return cursor.rowcount > 0

    @staticmethod
    def _row_to_project(row: sqlite3.Row) -> Project:
        return Project(name=row["name"], description=row["description"] or "",
                       id=row["id"], created_at=row["created_at"],
                       updated_at=row["updated_at"],
                       tags=json.loads(row["tags"] or "[]"))

    # -- missions ---------------------------------------------------------
    def save_mission(self, mission: Mission) -> Mission:
        self._conn.execute(
            "INSERT INTO missions (id, project_id, name, status, payload, created_at)"
            " VALUES (?, ?, ?, ?, ?, ?)"
            " ON CONFLICT(id) DO UPDATE SET project_id=excluded.project_id,"
            " name=excluded.name, status=excluded.status, payload=excluded.payload",
            (mission.id, mission.project_id, mission.name, mission.status.value,
             json.dumps(mission.to_dict()), mission.created_at))
        self._conn.commit()
        return mission

    def get_mission(self, mission_id: str) -> Mission | None:
        row = self._conn.execute("SELECT payload FROM missions WHERE id = ?",
                                 (mission_id,)).fetchone()
        return Mission.from_dict(json.loads(row["payload"])) if row else None

    def list_missions(self, project_id: str | None = None) -> list[Mission]:
        if project_id:
            rows = self._conn.execute(
                "SELECT payload FROM missions WHERE project_id = ? ORDER BY created_at",
                (project_id,)).fetchall()
        else:
            rows = self._conn.execute(
                "SELECT payload FROM missions ORDER BY created_at").fetchall()
        return [Mission.from_dict(json.loads(row["payload"])) for row in rows]

    def delete_mission(self, mission_id: str) -> bool:
        cursor = self._conn.execute("DELETE FROM missions WHERE id = ?", (mission_id,))
        self._conn.commit()
        return cursor.rowcount > 0

    # -- telemetry --------------------------------------------------------
    def save_telemetry_summary(self, summary: dict[str, Any],
                               mission_id: str | None = None,
                               source: str = "") -> int:
        cursor = self._conn.execute(
            "INSERT INTO telemetry_logs (mission_id, source, summary, imported_at)"
            " VALUES (?, ?, ?, ?)",
            (mission_id, source, json.dumps(summary), _now()))
        self._conn.commit()
        return int(cursor.lastrowid)

    def list_telemetry_summaries(self, mission_id: str | None = None) -> list[dict[str, Any]]:
        if mission_id:
            rows = self._conn.execute(
                "SELECT * FROM telemetry_logs WHERE mission_id = ? ORDER BY id",
                (mission_id,)).fetchall()
        else:
            rows = self._conn.execute(
                "SELECT * FROM telemetry_logs ORDER BY id").fetchall()
        return [{"id": row["id"], "mission_id": row["mission_id"],
                 "source": row["source"], "summary": json.loads(row["summary"]),
                 "imported_at": row["imported_at"]} for row in rows]

    def statistics(self) -> dict[str, Any]:
        def count(table: str) -> int:
            return int(self._conn.execute(f"SELECT COUNT(*) FROM {table}").fetchone()[0])
        return {"projects": count("projects"), "missions": count("missions"),
                "telemetry_logs": count("telemetry_logs"), "path": self.path}
