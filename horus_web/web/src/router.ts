/**
 * @file router.ts
 * @brief The screens of the page, the sub tabs of each, and the address of each.
 *
 * A screen is one line in `screens`. A sub tab is one line in the `tabs` of its screen; the bar of sub tabs is
 * shown for a screen that has more than one.
 */

import { Activity, Boxes, Play, SlidersHorizontal, Users } from '@lucide/vue';
import type { Component } from 'vue';
import { createRouter, createWebHashHistory } from 'vue-router';
import type { RouteRecordRaw } from 'vue-router';
import type { ScreenName } from './horus/locks';

/** A sub tab of a screen. */
export interface Tab {
  path: string /**< the last part of its address */;
  title: string;
  component: () => Promise<Component>;
}

/** A screen as the menu shows it. */
export interface Screen {
  name: ScreenName;
  title: string;
  icon: Component;
  component: () => Promise<Component> /**< the screen; with sub tabs, the frame around the tab that is open */;
  tabs?: Tab[];
}

/** The screens, in the order of the menu: the order of a session. */
export const screens: Screen[] = [
  { name: 'setup', title: 'Setup', icon: Boxes, component: () => import('./pages/SetupPage.vue') },
  { name: 'subjects', title: 'Subjects', icon: Users, component: () => import('./pages/SubjectsPage.vue') },
  {
    name: 'calibration',
    title: 'Calibration',
    icon: SlidersHorizontal,
    component: () => import('./pages/CalibrationPage.vue'),
  },
  {
    name: 'run',
    title: 'Run',
    icon: Play,
    component: () => import('./pages/RunPage.vue'),
    tabs: [{ path: 'protocol', title: 'Protocol', component: () => import('./pages/RunProtocol.vue') }],
  },
  { name: 'system', title: 'System', icon: Activity, component: () => import('./pages/SystemPage.vue') },
];

/**
 * Make the route of a screen, with one route below it for each sub tab.
 *
 * @param screen The screen.
 * @returns Its route. The address of a screen with sub tabs opens the first of them.
 */
function route(screen: Screen): RouteRecordRaw {
  const tabs = screen.tabs ?? [];
  if (tabs.length === 0) {
    return { path: `/${screen.name}`, component: screen.component, meta: { screen: screen.name } };
  }
  return {
    path: `/${screen.name}`,
    component: screen.component,
    meta: { screen: screen.name },
    redirect: `/${screen.name}/${tabs[0].path}`,
    children: tabs.map((tab) => ({ path: tab.path, component: tab.component })),
  };
}

/** Shows the screen that the address names. The address has a `#`, so the page works from any folder. */
export const router = createRouter({
  history: createWebHashHistory(),
  routes: [...screens.map(route), { path: '/:rest(.*)', redirect: `/${screens[0].name}` }],
});
