"""Unified model settings; explicit files take precedence over legacy env fields."""
import json
import os
from pathlib import Path
from .models import AgentModel,ModelProfile


class ModelConfig:
    def __init__(self,profiles,agents,default=None,vision=None):
        self.profiles,self.agents,self.default=profiles,agents,default
        self.vision = vision

    @classmethod
    def load(cls,path):
        try:data=json.loads(Path(path).read_text(encoding='utf-8-sig'))
        except (OSError,ValueError):raise ValueError('Cannot read LLM config JSON') from None
        if not isinstance(data,dict):raise ValueError('LLM config must be an object')
        if 'profiles' in data:
            if set(data)-{'version','default_profile','profiles','agents','note','vision_profile'}:raise ValueError('unknown LLM config fields')
            if type(data.get('version')) is not int or data['version']!=1:raise ValueError('LLM config version must be 1')
            raw,default=data['profiles'],data.get('default_profile')
        else:
            raw={k:v for k,v in data.items() if k not in ('note','agents')};default=None
        agents=data.get('agents',{})
        if not isinstance(raw,dict) or not raw or not isinstance(agents,dict):raise ValueError('invalid profiles or agents')
        profiles={}
        for name,values in raw.items():
            if not isinstance(values,dict):raise ValueError('profile must be an object')
            try:profiles[name]=ModelProfile(**values).validate()
            except (TypeError,ValueError):raise ValueError(f'invalid model profile {name}; check fields and request budget') from None
        if default is not None and (not isinstance(default,str) or default not in profiles):raise ValueError('unknown default profile')
        if any(not isinstance(name,str) or name not in profiles for name in agents.values()):raise ValueError('unknown agent profile')
        vision = data.get('vision_profile') if 'profiles' in data else None
        if vision is not None and (not isinstance(vision, str) or vision not in profiles):
            raise ValueError('unknown vision profile')
        return cls(profiles,agents,default,vision)

    def for_agent(self,agent,mode):
        name=self.agents.get(agent,self.default)
        if name not in self.profiles:raise ValueError(f'no model profile for {agent}')
        profile=self.profiles[name]
        if profile.mode!=mode:raise ValueError('profile and requested run modes differ')
        return profile

    def for_vision(self, agent, mode):
        profile = self.profiles[self.vision] if self.vision else self.for_agent(agent, mode)
        if profile.mode != mode:
            raise ValueError('vision profile and requested run modes differ')
        return profile


def load_settings(path=None):
    selected=path or os.environ.get('ROBOT_LLM_CONFIG')
    if selected:return ModelConfig.load(selected)
    default=Path(__file__).resolve().parents[1]/'config'/'llm.local.json'
    return ModelConfig.load(default) if default.is_file() else None


def main():
    import argparse
    p=argparse.ArgumentParser(description='Validate LLM settings without launching Isaac or sending requests')
    p.add_argument('--config',required=True);p.add_argument('--agents',nargs='+',default=['G1','G2','U1','U2'])
    p.add_argument('--mode',choices=['live','mock'],default='live')
    a=p.parse_args();settings=ModelConfig.load(a.config)
    for actor in a.agents:
        profile=settings.for_agent(actor,a.mode);AgentModel(actor,None,profile)
        print(actor,profile.provider,profile.model,profile.endpoint,'credential=SET' if a.mode=='live' else 'explicit mock')


if __name__=='__main__':main()
