import { normalizeMechanism } from './mechanism-model.js';

export const projectKey = 'rod-mechanism-studio.project.v1';

export function restoreProject(raw, fallback) {
  if (!raw || typeof raw !== 'object') throw Error('Choose a mechanism JSON object.');
  if (raw.format != null && raw.format !== 'rod-mechanism-studio') throw Error('This file is from a different application.');
  if (raw.format && raw.version !== 1) throw Error('This project version is not supported.');
  if (raw.name != null && typeof raw.name !== 'string') throw Error('The project name must be text.');
  const model = normalizeMechanism(raw.model ?? raw);
  return {
    model,
    name:(raw.name?.trim() || fallback || 'Untitled mechanism').slice(0,100),
    study:raw.study,
    physicsMode:raw.physicsMode === 'forced' ? 'forced' : 'real',
  };
}

// A failed read must never be followed by an automatic write of the example.
// Only a deliberate Save can replace an unreadable project or checkpoint.
export function projectStore(getStorage = () => window.localStorage) {
  const protectedKeys = new Set();
  function read(key) {
    try {
      const value = getStorage().getItem(key);
      if (value === null) return null;
      const project = restoreProject(JSON.parse(value));
      protectedKeys.delete(key);
      return project;
    } catch (error) {
      protectedKeys.add(key);
      throw error;
    }
  }
  function write(key, project, explicit = false) {
    if (protectedKeys.has(key) && !explicit) return false;
    try {
      getStorage().setItem(key,JSON.stringify(project));
      protectedKeys.delete(key);
      return true;
    } catch {
      return false;
    }
  }
  return {read, write};
}
