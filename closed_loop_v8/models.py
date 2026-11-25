"""Provider boundary shared by independent robot Agent sessions.

No provider credentials or reasoning traces are written to event logs.
"""
from __future__ import annotations

from dataclasses import dataclass,field
from concurrent.futures import CancelledError
import math
import copy
import json
import os
import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request


DEFAULTS = {
    'deepseek': ('https://api.deepseek.com', 'DEEPSEEK_API_KEY', 'DEEPSEEK'),
    'kimi': ('https://api.moonshot.ai/v1', 'MOONSHOT_API_KEY', 'MOONSHOT'),
    'generic': ('', 'ROBOT_LLM_API_KEY', 'ROBOT_LLM'),
}


@dataclass(frozen=True)
class ModelProfile:
    provider: str
    mode: str
    model: str
    base_url: str = ''
    api_key_env: str = ''
    timeout: float = 30.0
    attempts: int = 2
    max_tokens: int = 1600
    api_key: str = field(default='',repr=False,compare=False)

    @classmethod
    def from_env(cls, provider=None, mode=None):
        provider = provider or os.environ.get('ROBOT_LLM_PROVIDER', 'deepseek')
        if provider not in DEFAULTS: raise ValueError(f'unknown provider: {provider}')
        base, key, prefix = DEFAULTS[provider]
        return cls(provider, mode or os.environ.get('ROBOT_LLM_MODE', 'live'),
                   os.environ.get('ROBOT_LLM_MODEL') or os.environ.get(prefix+'_MODEL', ''),
                   os.environ.get('ROBOT_LLM_BASE_URL') or os.environ.get(prefix+'_BASE_URL', base),
                   os.environ.get('ROBOT_LLM_API_KEY_ENV', key))

    @property
    def endpoint(self):
        base = (self.base_url or DEFAULTS[self.provider][0]).rstrip('/')
        return base if base.endswith('/chat/completions') else base+'/chat/completions'

    def validate(self):
        if self.provider not in DEFAULTS: raise ValueError('unknown provider')
        if self.mode not in ('live', 'mock'): raise ValueError('mode must be live or mock')
        if not isinstance(self.model,str) or not self.model.strip(): raise ValueError('configure model in LLM config or environment')
        if not isinstance(self.base_url,str) or not isinstance(self.api_key,str) or not isinstance(self.api_key_env,str):
            raise ValueError('model URL and key settings must be strings')
        parsed = urllib.parse.urlparse(self.endpoint)
        if parsed.scheme not in ('http','https') or not parsed.hostname or parsed.username or parsed.password or parsed.query or parsed.fragment:
            raise ValueError('model endpoint must be an HTTP URL without credentials')
        local = parsed.hostname in ('localhost','127.0.0.1','::1')
        if self.mode == 'mock' and not local: raise ValueError('mock endpoint must be loopback')
        if self.mode == 'live' and (local or parsed.scheme != 'https'):
            raise ValueError('live model requires a non-loopback HTTPS endpoint')
        if (type(self.timeout) not in (int,float) or not math.isfinite(self.timeout) or not 0<self.timeout<=120
            or type(self.attempts) is not int or not 1<=self.attempts<=3
            or type(self.max_tokens) is not int or not 0<self.max_tokens<=65536):
            raise ValueError('invalid model request budget')
        return self

    def payload(self, messages, tools=None):
        body = {'model':self.model, 'messages':copy.deepcopy(messages), 'max_tokens':self.max_tokens}
        # Omit sampling defaults: Kimi models reject unsupported temperature=0.
        if tools: body['tools'] = copy.deepcopy(tools)
        return body


class AgentModel:
    _slots = threading.BoundedSemaphore(4)

    def __init__(self, owner, log, profile: ModelProfile | None = None):
        self.owner, self.log = owner, log
        self.profile = (profile or ModelProfile.from_env()).validate()
        if self.profile.model=='YOUR_MODEL_ID':raise ValueError('Replace YOUR_MODEL_ID in the selected LLM profile')
        key_name = self.profile.api_key_env or DEFAULTS[self.profile.provider][1]
        self._key = (self.profile.api_key or os.environ.get(key_name, '')) if self.profile.mode=='live' else ''
        if self.profile.mode == 'live' and not self._key.strip():
            raise ValueError(f'{key_name} missing; live model not started')
        self.model, self.calls, self.successes = self.profile.model, 0, 0
        self.last_receipt=None
        self.cancel_requested=None

    @staticmethod
    def content_json(content):
        if not isinstance(content, str): raise ValueError('model did not return JSON text')
        text = content.strip()
        if text.startswith('```'):
            text = re.sub(r'^```(?:json)?\s*|\s*```$', '', text, flags=re.S)
        try: result = json.loads(text)
        except (TypeError,json.JSONDecodeError) as exc: raise ValueError('invalid model JSON') from exc
        if not isinstance(result, dict): raise ValueError('model decision must be an object')
        return result

    def turn(self, messages, tools=None, *, layer='device', tick=None):
        profile = self.profile
        cancel = self.cancel_requested
        if cancel is not None and cancel.is_set():raise CancelledError()
        payload = profile.payload(messages, tools)
        # The bounded slot only gates inference, never the simulation thread.
        if not self._slots.acquire(timeout=profile.timeout): raise TimeoutError('model queue timeout')
        try:
            for attempt in range(1, profile.attempts+1):
                if cancel is not None and cancel.is_set():raise CancelledError()
                self.calls += 1
                started = time.perf_counter()
                try:
                    request = urllib.request.Request(profile.endpoint, json.dumps(payload).encode(),
                        {'Content-Type':'application/json','Authorization':'Bearer '+(self._key or 'explicit-mock')},
                        method='POST')
                    with urllib.request.urlopen(request, timeout=profile.timeout) as response:
                        result = json.loads(response.read(8*1024*1024).decode())
                    if cancel is not None and cancel.is_set():raise CancelledError()
                    choice = result['choices'][0]
                    if choice.get('finish_reason') == 'length': raise ValueError('model response truncated')
                    message = choice['message']
                    if message.get('role') != 'assistant': raise ValueError('invalid assistant response')
                    if not message.get('content') and not message.get('tool_calls'):
                        raise ValueError('empty assistant response')
                    for tool in message.get('tool_calls') or []:
                        if tool.get('type') != 'function' or not tool.get('id'):
                            raise ValueError('invalid tool-call envelope')
                        if not isinstance(json.loads(tool['function']['arguments']), dict):
                            raise ValueError('tool arguments must be an object')
                    self.successes += 1
                    self.last_receipt={'owner':self.owner,'mode':profile.mode,'provider':profile.provider,
                                       'model':result.get('model',profile.model),'response_id':result.get('id'),
                                       'request_number':self.calls}
                    self.log.write(event='model_response',owner=self.owner,layer=layer,tick=tick,
                        mode=profile.mode,provider=profile.provider,requested_model=profile.model,
                        model=result.get('model'),response_id=result.get('id'),usage=result.get('usage'),
                        latency_ms=round((time.perf_counter()-started)*1000,2),status='success')
                    # Keep the full assistant message for provider-required protocol fields.
                    return copy.deepcopy(message)
                except CancelledError:raise
                except Exception as exc:
                    code = getattr(exc,'code',None)
                    reasons={'model response truncated':'response_truncated','empty assistant response':'empty_response',
                             'invalid assistant response':'invalid_role','invalid tool-call envelope':'invalid_tool_envelope',
                             'tool arguments must be an object':'invalid_tool_arguments'}
                    reason=reasons.get(str(exc),'invalid_json' if isinstance(exc,json.JSONDecodeError) else 'provider_or_transport_error')
                    self.log.write(event='model_error',owner=self.owner,mode=profile.mode,
                        provider=profile.provider,tick=tick,attempt=attempt,
                        error_type=type(exc).__name__,http_status=code,error_reason=reason)
                    retryable = isinstance(exc, (TimeoutError,urllib.error.URLError))
                    if isinstance(exc,urllib.error.HTTPError): retryable = code == 429 or code >= 500
                    if attempt == profile.attempts or not retryable:
                        # Never expose provider response bodies which may reflect credentials.
                        raise RuntimeError(f'model request failed: {type(exc).__name__}, HTTP {code}, reason={reason}') from None
                    time.sleep(0.25*attempt)
        finally: self._slots.release()

    def decide(self, layer, instruction, context, tick=None):
        message = self.turn([
            {'role':'system','content':'Return one JSON object matching the instruction. No markdown.'},
            {'role':'user','content':instruction+'\nContext:\n'+json.dumps(context,ensure_ascii=False)}
        ],layer=layer,tick=tick)
        parsed = self.content_json(message.get('content'))
        self.log.write(event='llm_decision',owner=self.owner,layer=layer,tick=tick,
                       mode=self.profile.mode,provider=self.profile.provider,model=self.model,parsed=parsed)
        return parsed
