"""Exercise the installed CLI in a disposable home without a Gateway or login."""
import json
import os
from pathlib import Path
import subprocess
import tempfile


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as home:
        state = Path(home) / ".openclaw"
        config = state / "openclaw.json"
        env = dict(PATH=os.environ["PATH"], HOME=home, OPENCLAW_STATE_DIR=str(state),
                   OPENCLAW_CONFIG_PATH=str(config))
        for attempt in range(2):
            subprocess.run(["bash", Path(__file__).with_name("setup.sh")], env=env, check=True)
            data = json.loads(config.read_text())
            defaults = data["agents"]["defaults"]
            assert defaults["model"]["primary"] == "openai/gpt-6-luna"
            assert defaults["thinkingDefault"] == "low"
            models = data["models"]["providers"]["openai"]["models"]
            assert len(models) == 1 and models[0]["id"] == "gpt-6-luna"
            assert models[0]["api"] == "openai-chatgpt-responses"
            assert "agentRuntime" not in models[0]
            assert data["plugins"]["entries"]["opendelivery-tools"]["enabled"]
            assert data["agents"]["entries"]["main"]["tools"]["alsoAllow"] == ["od_read", "od_submit"]
            if attempt == 0:
                defaults["model"]["primary"] = "openai/old-model"
                data["gateway"]["port"] = 34567
                config.write_text(json.dumps(data))
            else:
                assert data["gateway"]["port"] == 34567
