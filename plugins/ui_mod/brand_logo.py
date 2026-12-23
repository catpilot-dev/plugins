"""Which logo file a car gets. No UI imports: safe to import from any hook."""
import os


def logo_name(CP, logo_dir):
  """The car's own make (first fingerprint token with a <token>.png in logo_dir), else CP.brand, else None."""
  tokens = getattr(CP, 'carFingerprint', '').lower().split('_')
  for name in (*tokens, getattr(CP, 'brand', '')):
    if name and os.path.isfile(os.path.join(logo_dir, f'{name}.png')):
      return name
  return None
