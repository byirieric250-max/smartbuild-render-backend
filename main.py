
import json
import os
import sys
import uuid
import asyncio
import tempfile
from pathlib import Path

from fastapi import FastAPI, UploadFile, File, Form, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse


# --------------------------------------------------
# PROJECT CONFIGURATION
# --------------------------------------------------

BASE_DIR = Path(__file__).resolve().parent
ENGINE_PATH = BASE_DIR / "scripts" / "bim_takeoff.py"

ALLOWED_EXTENSIONS = {".ifc", ".dxf", ".json"}
MAX_UPLOAD_SIZE = 100 * 1024 * 1024
PROCESS_TIMEOUT = 300

FRONTEND_ORIGINS = [
    origin.strip()
    for origin in os.getenv(
        "FRONTEND_ORIGINS",
        "https://donath-build-rw.rf.gd,http://localhost:3000,http://127.0.0.1:3000,http://localhost:3001,http://127.0.0.1:3001",
    ).split(",")
    if origin.strip()
]

app = FastAPI(
    title="SmartBuild Rwanda BIM API",
    version="1.0.0",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["GET", "POST", "OPTIONS"],
    allow_headers=["*"],
)


# --------------------------------------------------
# HEALTH CHECK
# --------------------------------------------------

@app.get("/")
async def health_check():
    return {
        "status": "online",
        "service": "SmartBuild Rwanda BIM API",
        "engine_available": ENGINE_PATH.exists(),
    }


# --------------------------------------------------
# VALIDATION
# --------------------------------------------------

def validate_engine():
    if not ENGINE_PATH.exists():
        raise HTTPException(
            status_code=500,
            detail="BIM extraction engine was not found.",
        )


def validate_project_id(project_id):
    if not project_id or len(project_id) > 150:
        raise HTTPException(
            status_code=400,
            detail="A valid project ID is required.",
        )


def run_engine(file_path, project_id, batch_id, options, mode="import"):
    validate_engine()

    command = [
        sys.executable,
        str(ENGINE_PATH),
        str(file_path),
        str(project_id),
        str(batch_id),
        json.dumps(options),
    ]

    if mode:
        command.append(mode)

    import subprocess

    try:
        result = subprocess.run(
            command,
            cwd=str(BASE_DIR),
            capture_output=True,
            text=True,
            timeout=PROCESS_TIMEOUT,
            check=False,
        )
    except subprocess.TimeoutExpired:
        raise HTTPException(
            status_code=504,
            detail="BIM extraction timed out.",
        )

    if result.returncode != 0:
        error_text = result.stderr.strip() or result.stdout.strip()

        try:
            error_data = json.loads(error_text)
            error_text = error_data.get("error", error_text)
        except (json.JSONDecodeError, AttributeError):
            pass

        raise HTTPException(
            status_code=422,
            detail=error_text or "BIM extraction failed.",
        )

    try:
        data = json.loads(result.stdout)
    except json.JSONDecodeError:
        raise HTTPException(
            status_code=500,
            detail="The BIM engine returned invalid JSON.",
        )

    if not isinstance(data, dict) or "rows" not in data:
        raise HTTPException(
            status_code=500,
            detail="The BIM engine returned an incomplete result.",
        )

    return data


# --------------------------------------------------
# BIM FILE UPLOAD
# --------------------------------------------------

@app.post("/api/bim-takeoff")
async def bim_takeoff_upload(
    request: Request,
    file: UploadFile = File(None),
    projectId: str = Form(None),
    options: str = Form("{}"),
):
    validate_project_id(projectId)

    if file is None:
        raise HTTPException(
            status_code=400,
            detail="No BIM file was uploaded.",
        )

    extension = Path(file.filename or "").suffix.lower()

    if extension not in ALLOWED_EXTENSIONS:
        raise HTTPException(
            status_code=415,
            detail="Supported uploads: IFC, DXF and normalized BIM JSON.",
        )

    try:
        extraction_options = json.loads(options or "{}")
    except json.JSONDecodeError:
        raise HTTPException(
            status_code=400,
            detail="Extraction options must contain valid JSON.",
        )

    if not isinstance(extraction_options, dict):
        raise HTTPException(
            status_code=400,
            detail="Extraction options must be a JSON object.",
        )

    batch_id = str(uuid.uuid4())

    temporary_path = None

    try:
        with tempfile.NamedTemporaryFile(
            suffix=extension,
            delete=False,
        ) as temporary_file:
            temporary_path = Path(temporary_file.name)

            total_size = 0

            while True:
                chunk = await file.read(1024 * 1024)

                if not chunk:
                    break

                total_size += len(chunk)

                if total_size > MAX_UPLOAD_SIZE:
                    raise HTTPException(
                        status_code=413,
                        detail="Uploaded file exceeds the 100 MB limit.",
                    )

                temporary_file.write(chunk)

        result = await asyncio.to_thread(
            run_engine,
            temporary_path,
            projectId,
            batch_id,
            extraction_options,
            "import",
        )

        result["batchId"] = batch_id
        result["sourceFile"] = file.filename

        return result

    finally:
        await file.close()

        if temporary_path and temporary_path.exists():
            temporary_path.unlink(missing_ok=True)


# --------------------------------------------------
# WALL ROW RECALCULATION
# --------------------------------------------------

@app.post("/api/bim-takeoff/resolve")
async def resolve_rows(request: Request):
    try:
        payload = await request.json()
    except Exception:
        raise HTTPException(
            status_code=400,
            detail="Request body must contain valid JSON.",
        )

    project_id = payload.get("projectId")
    rows = payload.get("rows")
    options = payload.get("options") or {}

    validate_project_id(project_id)

    if not isinstance(rows, list):
        raise HTTPException(
            status_code=400,
            detail="Rows must be provided as a list.",
        )

    if not isinstance(options, dict):
        raise HTTPException(
            status_code=400,
            detail="Options must be a JSON object.",
        )

    batch_ids = {
        str(row.get("importBatchId"))
        for row in rows
        if isinstance(row, dict) and row.get("importBatchId")
    }

    if len(batch_ids) > 1:
        raise HTTPException(
            status_code=400,
            detail="Rows must belong to the same import batch.",
        )

    batch_id = next(iter(batch_ids), str(uuid.uuid4()))

    temporary_path = None

    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            suffix=".json",
            encoding="utf-8",
            delete=False,
        ) as temporary_file:
            temporary_path = Path(temporary_file.name)
            json.dump(rows, temporary_file)

        result = await asyncio.to_thread(
            run_engine,
            temporary_path,
            project_id,
            batch_id,
            options,
            "resolve",
        )

        return result

    finally:
        if temporary_path and temporary_path.exists():
            temporary_path.unlink(missing_ok=True)


# --------------------------------------------------
# ERROR RESPONSE
# --------------------------------------------------

@app.exception_handler(HTTPException)
async def http_error_handler(request: Request, exc: HTTPException):
    return JSONResponse(
        status_code=exc.status_code,
        content={"error": exc.detail},
    )
