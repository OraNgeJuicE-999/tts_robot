import httpx

VALID_REPORT_STATUSES = {"arrived", "failed", "cancelled"}


class DogBridgeError(RuntimeError):
    def __init__(self, message, status_code=None):
        super().__init__(message)
        self.status_code = status_code


class DogBridgeClient:
    def __init__(self, base_url="http://127.0.0.1:8090", timeout=10.0):
        self.base_url = base_url
        self.timeout = timeout

    async def get_next_command(self):
        response = await self._request("GET", "/bridge/v1/commands/next")
        if response.status_code == 204:
            return None
        return self._json(response)

    async def ack(self, message_id):
        try:
            await self._request("POST", f"/bridge/v1/commands/{message_id}/ack")
        except DogBridgeError as exc:
            if exc.status_code == 409:
                return False
            raise
        return True

    async def post_report(self, command_id, status, detail=""):
        if status not in VALID_REPORT_STATUSES:
            raise ValueError(f"invalid navigation status: {status!r}")
        response = await self._request(
            "POST", "/bridge/v1/navigation/reports",
            json={"command_id": command_id, "status": status, "detail": detail},
        )
        return self._json(response)

    async def post_image(self, command_id, image_bytes, *, filename="frame.jpg",
                          mime_type="image/jpeg", capture_id=None):
        data = {"command_id": command_id}
        if capture_id is not None:
            data["capture_id"] = capture_id
        response = await self._request(
            "POST", "/bridge/v1/images",
            data=data,
            files={"file": (filename, image_bytes, mime_type)},
        )
        return self._json(response)

    async def get_image_status(self, capture_id):
        response = await self._request("GET", f"/bridge/v1/images/{capture_id}")
        return self._json(response)

    async def close(self):
        pass

    async def _request(self, method, path, **kwargs):
        try:
            async with httpx.AsyncClient(base_url=self.base_url, timeout=self.timeout) as http:
                response = await http.request(method, path, **kwargs)
        except httpx.HTTPError as exc:
            raise DogBridgeError(f"bridge request failed: {method} {path}") from exc
        if response.status_code not in (200, 202, 204):
            raise DogBridgeError(
                f"bridge request failed ({response.status_code}): {method} {path}: {response.text}",
                status_code=response.status_code,
            )
        return response

    @staticmethod
    def _json(response):
        try:
            return response.json()
        except ValueError as exc:
            raise DogBridgeError("bridge returned invalid JSON") from exc
