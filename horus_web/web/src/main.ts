/**
 * @file main.ts
 * @brief Starts the page: the look, the connection to HORUS, and the first screen.
 */

import { createApp } from 'vue';
import '@fontsource/inter/400.css';
import '@fontsource/inter/500.css';
import '@fontsource/inter/700.css';
import '@fontsource/jetbrains-mono/400.css';
import './theme/tokens.css';
import './theme/parts.css';
import App from './shell/App.vue';
import { start } from './horus';
import { router } from './router';
import { applyTheme, storedTheme } from './theme/theme';

applyTheme(storedTheme());
start();
createApp(App).use(router).mount('#app');
